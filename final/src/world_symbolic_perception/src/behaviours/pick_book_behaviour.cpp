#include "world_symbolic_perception/behaviours/pick_book_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include "world_symbolic_perception/planar_control.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include <control_msgs/msg/joint_tolerance.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/time.h>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

using namespace std::chrono_literals;

PickBookBehaviour::PickBookBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: StatefulActionNode(name, conf), node(params.nh)
{
    this->model_states_sub = this->node->create_subscription<gazebo_msgs::msg::ModelStates>(
        "/gazebo/model_states", 1, [this](const gazebo_msgs::msg::ModelStates::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->latest_states = msg;
        });
    this->move_client = rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(this->node, "/move_action");
    this->tf_buffer = std::make_shared<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer, this->node, false);
    this->cartesian_client = this->node->create_client<moveit_msgs::srv::GetCartesianPath>("/compute_cartesian_path");
    this->execute_client = rclcpp_action::create_client<moveit_msgs::action::ExecuteTrajectory>(this->node, "/execute_trajectory");
    this->gripper_client = rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
        this->node, "/gripper_controller/follow_joint_trajectory");
    this->cmd_vel_pub = this->node->create_publisher<geometry_msgs::msg::Twist>("/mobile_base_controller/cmd_vel_unstamped", 10);
    this->wakeup_timer = this->node->create_wall_timer(100ms, [this]() {
        if (this->status() == NodeStatus::RUNNING) this->emitWakeUpSignal();
    });
    this->hold_timer = this->node->create_wall_timer(50ms, [this]() {
        if (!this->holding) return;
        gazebo_msgs::msg::ModelStates::SharedPtr states;
        std::string robot;
        double gx, gy, gyaw;
        {
            std::lock_guard<std::mutex> lock(this->mutex);
            states = this->latest_states;
            robot = this->hold_robot;
            gx = this->hold_x; gy = this->hold_y; gyaw = this->hold_yaw;
        }
        geometry_msgs::msg::Twist cmd;
        if (states)
        {
            for (size_t i = 0; i < states->name.size(); ++i)
            {
                if (states->name[i] != robot) continue;
                const double yaw = planar_control::yaw_of(states->pose[i]);
                const double wx = planar_control::clip(1.2 * (gx - states->pose[i].position.x), 0.07);
                const double wy = planar_control::clip(1.2 * (gy - states->pose[i].position.y), 0.07);
                planar_control::world_to_base(wx, wy, yaw, cmd.linear.x, cmd.linear.y);
                cmd.angular.z = planar_control::clip(2.0 * planar_control::wrap_angle(gyaw - yaw), 0.3);
            }
        }
        this->cmd_vel_pub->publish(cmd);
    });
}

bool PickBookBehaviour::wait_until_still(const std::string& robot, double timeout_s)
{
    const auto start = std::chrono::steady_clock::now();
    auto still_since = start;
    bool was_still = false;
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < timeout_s && !this->halt_requested)
    {
        gazebo_msgs::msg::ModelStates::SharedPtr states;
        double gx = 0.0, gy = 0.0;
        {
            std::lock_guard<std::mutex> lock(this->mutex);
            states = this->latest_states;
            gx = this->hold_x;
            gy = this->hold_y;
        }
        double speed = 1e9, pos_err = 1e9;
        if (states)
        {
            for (size_t i = 0; i < states->name.size() && i < states->twist.size(); ++i)
            {
                if (states->name[i] == robot)
                {
                    speed = std::hypot(states->twist[i].linear.x, states->twist[i].linear.y);
                    pos_err = std::hypot(states->pose[i].position.x - gx, states->pose[i].position.y - gy);
                }
            }
        }
        const auto now = std::chrono::steady_clock::now();
        if (speed < 0.02 && pos_err < 0.03)
        {
            if (!was_still) { was_still = true; still_since = now; }
            if (now - still_since > 700ms) return true;
        }
        else
        {
            was_still = false;
        }
        std::this_thread::sleep_for(100ms);
    }
    return false;
}

bool PickBookBehaviour::get_model_world_point(const std::string& model, geometry_msgs::msg::Point& pt)
{
    gazebo_msgs::msg::ModelStates::SharedPtr states;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        states = this->latest_states;
    }
    if (!states) return false;
    for (size_t i = 0; i < states->name.size(); ++i)
    {
        if (states->name[i] == model)
        {
            pt = states->pose[i].position;
            return true;
        }
    }
    return false;
}

bool PickBookBehaviour::refresh_targets(const std::string& object, const std::string& robot, const std::string& shelf_name,
                                        geometry_msgs::msg::Point& object_pos)
{
    if (!this->get_object_in_base_frame(object, robot, object_pos)) return false;

    this->shelf_pose.reset();
    geometry_msgs::msg::Point shelf_pos;
    double shelf_yaw = 0.0;
    if (!shelf_name.empty() && this->get_object_in_base_frame(shelf_name, robot, shelf_pos, &shelf_yaw))
    {
        const double local_y = -0.195;
        geometry_msgs::msg::Pose pose;
        pose.position.x = shelf_pos.x - std::sin(shelf_yaw) * local_y;
        pose.position.y = shelf_pos.y + std::cos(shelf_yaw) * local_y;
        pose.position.z = shelf_pos.z + 0.5 * this->shelf_height;
        pose.orientation.z = std::sin(shelf_yaw / 2.0);
        pose.orientation.w = std::cos(shelf_yaw / 2.0);
        this->shelf_pose = pose;
    }
    return true;
}

PortsList PickBookBehaviour::providedPorts()
{
    return { InputPort<std::string>("object_name", "book_1", "Gazebo model name of the book to pick"),
             InputPort<std::string>("robot_name", "tiago", "Gazebo model name of the robot"),
             InputPort<std::string>("shelf_name", "bookshelf", "Gazebo model name of the bookshelf obstacle"),
             InputPort<double>("shelf_width", 0.90, "Bookshelf width (m)"),
             InputPort<double>("shelf_depth", 0.40, "Bookshelf depth (m)"),
             InputPort<double>("shelf_height", 1.20, "Bookshelf height (m)"),
             InputPort<std::string>("arm_group", "arm_torso", "MoveIt planning group"),
             InputPort<std::string>("ee_link", "gripper_grasping_frame", "End effector link"),
             InputPort<std::string>("base_frame", "base_footprint", "Target reference frame"),
             InputPort<double>("spine_offset", 0.09, "Distance from book centre to its front spine (m)"),
             InputPort<double>("grasp_height", 0.12, "Gripper height above the book model origin (m)"),
             InputPort<double>("approach_distance", 0.21, "Pre-grasp standoff in front of the book spine (m)"),
             InputPort<double>("insert_depth", 0.015, "Offset past the front spine for gripper_grasping_frame (m)"),
             InputPort<double>("shelf_lift", 0.05, "Vertical lift while rotating book onto horizontal lower finger (m)"),
             InputPort<double>("pull_distance", 0.13, "Cartesian pull-back distance with the arm (m)"),
             InputPort<double>("back_off_distance", 0.28, "Base retreat distance after cradling the book (m)"),
             InputPort<double>("lift_height", 0.05, "Final vertical lift above initial grasp height (m)"),
             InputPort<double>("grasp_roll", 0.0, "End effector roll in base frame (rad); 0 = fingers close horizontally"),
             InputPort<double>("grasp_pitch", 0.0, "End effector pitch in base frame (rad)"),
             InputPort<double>("grasp_yaw", 0.0, "End effector yaw in base frame (rad)"),
             InputPort<double>("orientation_tolerance", 0.07, "Orientation tolerance (rad)"),
             InputPort<double>("gripper_open", 0.044, "Finger joint position when open (m)"),
             InputPort<double>("gripper_closed", 0.0155, "Finger joint position when closed on the 4cm book (m)") };
}

bool PickBookBehaviour::get_object_in_base_frame(const std::string& object, const std::string& robot, geometry_msgs::msg::Point& out,
                                                 double* relative_yaw)
{
    gazebo_msgs::msg::ModelStates::SharedPtr states;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        states = this->latest_states;
    }
    if (!states) return false;

    int robot_idx = -1, object_idx = -1;
    for (size_t i = 0; i < states->name.size(); ++i)
    {
        if (states->name[i] == robot) robot_idx = static_cast<int>(i);
        if (states->name[i] == object) object_idx = static_cast<int>(i);
    }
    if (robot_idx < 0 || object_idx < 0) return false;

    const auto& r = states->pose[robot_idx];
    const auto& o = states->pose[object_idx];
    const double yaw = planar_control::yaw_of(r);
    const double dx = o.position.x - r.position.x, dy = o.position.y - r.position.y;
    out.x = std::cos(yaw) * dx + std::sin(yaw) * dy;
    out.y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    out.z = o.position.z - r.position.z;
    if (relative_yaw)
    {
        *relative_yaw = planar_control::yaw_of(o) - yaw;
    }
    return true;
}

bool PickBookBehaviour::move_arm(const std::string& group, const std::string& ee_link, const std::string& frame,
                                 const geometry_msgs::msg::Point& target, double roll, double pitch, double yaw, double tolerance,
                                 double planning_time)
{
    if (!this->move_client->wait_for_action_server(5s))
    {
        RCLCPP_ERROR(this->node->get_logger(), "MoveIt action /move_action not available. Launch with moveit:=True");
        this->last_move_error = -100;
        return false;
    }
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);

    moveit_msgs::action::MoveGroup::Goal goal;
    auto& req = goal.request;
    req.group_name = group;
    req.num_planning_attempts = 8;
    req.allowed_planning_time = planning_time;
    req.max_velocity_scaling_factor = 0.3;
    req.max_acceleration_scaling_factor = 0.3;
    req.start_state.is_diff = true;

    moveit_msgs::msg::Constraints constraints;

    moveit_msgs::msg::PositionConstraint pos;
    pos.header.frame_id = frame;
    pos.link_name = ee_link;
    shape_msgs::msg::SolidPrimitive sphere;
    sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
    sphere.dimensions = {0.01};
    pos.constraint_region.primitives.push_back(sphere);
    geometry_msgs::msg::Pose region_pose;
    region_pose.position = target;
    region_pose.orientation.w = 1.0;
    pos.constraint_region.primitive_poses.push_back(region_pose);
    pos.weight = 1.0;
    constraints.position_constraints.push_back(pos);

    moveit_msgs::msg::OrientationConstraint ori;
    ori.header.frame_id = frame;
    ori.link_name = ee_link;
    ori.orientation.x = q.x(); ori.orientation.y = q.y(); ori.orientation.z = q.z(); ori.orientation.w = q.w();
    ori.absolute_x_axis_tolerance = tolerance;
    ori.absolute_y_axis_tolerance = std::max(tolerance, 0.12);
    ori.absolute_z_axis_tolerance = tolerance;
    ori.weight = 1.0;
    constraints.orientation_constraints.push_back(ori);

    req.goal_constraints.push_back(constraints);
    if (this->shelf_pose)
    {
        moveit_msgs::msg::CollisionObject shelf;
        shelf.header.frame_id = frame;
        shelf.id = "bookshelf_obstacle";
        shape_msgs::msg::SolidPrimitive box;
        box.type = shape_msgs::msg::SolidPrimitive::BOX;
        box.dimensions = {this->shelf_width, this->shelf_depth, this->shelf_height};
        shelf.primitives.push_back(box);
        shelf.primitive_poses.push_back(*this->shelf_pose);
        shelf.operation = moveit_msgs::msg::CollisionObject::ADD;
        goal.planning_options.planning_scene_diff.world.collision_objects.push_back(shelf);
    }
    goal.planning_options.plan_only = false;
    goal.planning_options.planning_scene_diff.is_diff = true;
    goal.planning_options.planning_scene_diff.robot_state.is_diff = true;

    auto goal_handle_future = this->move_client->async_send_goal(goal);
    this->last_move_error = -101;
    if (goal_handle_future.wait_for(10s) != std::future_status::ready) return false;
    auto goal_handle = goal_handle_future.get();
    if (!goal_handle) return false;
    auto result_future = this->move_client->async_get_result(goal_handle);
    if (result_future.wait_for(90s) != std::future_status::ready) return false;
    const auto result = result_future.get();
    this->last_move_error = result.result ? result.result->error_code.val : -102;
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED ||
        result.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
        RCLCPP_ERROR(this->node->get_logger(), "MoveIt failed to reach (%.2f, %.2f, %.2f), error code %d",
                     target.x, target.y, target.z, this->last_move_error);
        return false;
    }
    return true;
}

bool PickBookBehaviour::move_line(const std::string& group, const std::string& ee_link, const std::string& frame,
                                  const geometry_msgs::msg::Point& target, double roll, double pitch, double yaw,
                                  bool keep_current_orientation)
{
    if (!this->cartesian_client->wait_for_service(5s) || !this->execute_client->wait_for_action_server(5s))
    {
        RCLCPP_ERROR(this->node->get_logger(), "MoveIt /compute_cartesian_path or /execute_trajectory not available");
        return false;
    }
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    auto req = std::make_shared<moveit_msgs::srv::GetCartesianPath::Request>();
    req->header.frame_id = frame;
    req->start_state.is_diff = true;
    req->group_name = group;
    req->link_name = ee_link;
    geometry_msgs::msg::Pose wp;
    wp.position = target;
    wp.orientation.x = q.x(); wp.orientation.y = q.y(); wp.orientation.z = q.z(); wp.orientation.w = q.w();
    if (keep_current_orientation)
    {
        try
        {
            const auto tf = this->tf_buffer->lookupTransform(frame, ee_link, tf2::TimePointZero);
            wp.orientation = tf.transform.rotation;
            RCLCPP_INFO(this->node->get_logger(), "Cartesian move from (%.3f, %.3f, %.3f) to (%.3f, %.3f, %.3f)",
                        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z,
                        target.x, target.y, target.z);
        }
        catch (const std::exception& e)
        {
            RCLCPP_WARN(this->node->get_logger(), "Cannot read hand pose (%s), using nominal orientation", e.what());
        }
    }
    else
    {
        RCLCPP_INFO(this->node->get_logger(), "Cartesian pose move to (%.3f, %.3f, %.3f) rpy=(%.2f, %.2f, %.2f)",
                    target.x, target.y, target.z, roll, pitch, yaw);
    }
    req->waypoints.push_back(wp);
    req->max_step = 0.01;
    req->jump_threshold = 0.0;
    req->avoid_collisions = false;

    auto response_future = this->cartesian_client->async_send_request(req);
    if (response_future.wait_for(10s) != std::future_status::ready) return false;
    const auto response = response_future.get();
    if (response->fraction < 0.90)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Only %.0f%% of Cartesian line to (%.2f, %.2f, %.2f) planned",
                     response->fraction * 100.0, target.x, target.y, target.z);
        return false;
    }
    moveit_msgs::action::ExecuteTrajectory::Goal goal;
    goal.trajectory = response->solution;
    auto goal_handle_future = this->execute_client->async_send_goal(goal);
    if (goal_handle_future.wait_for(10s) != std::future_status::ready) return false;
    auto goal_handle = goal_handle_future.get();
    if (!goal_handle) return false;
    auto result_future = this->execute_client->async_get_result(goal_handle);
    if (result_future.wait_for(60s) != std::future_status::ready) return false;
    const auto result = result_future.get();
    this->last_move_error = result.result ? result.result->error_code.val : -102;
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED ||
        result.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Failed executing Cartesian move to (%.2f, %.2f, %.2f), error code %d",
                     target.x, target.y, target.z, this->last_move_error);
        return false;
    }
    return true;
}

bool PickBookBehaviour::move_gripper(double position)
{
    if (!this->gripper_client->wait_for_action_server(5s))
    {
        RCLCPP_ERROR(this->node->get_logger(), "Gripper action /gripper_controller/follow_joint_trajectory not available");
        return false;
    }
    control_msgs::action::FollowJointTrajectory::Goal goal;
    goal.trajectory.joint_names = {"gripper_left_finger_joint", "gripper_right_finger_joint"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {position, position};
    point.time_from_start = rclcpp::Duration::from_seconds(1.5);
    goal.trajectory.points.push_back(point);

    control_msgs::msg::JointTolerance tol_l, tol_r;
    tol_l.name = "gripper_left_finger_joint";
    tol_l.position = 0.05;
    tol_r.name = "gripper_right_finger_joint";
    tol_r.position = 0.05;
    goal.goal_tolerance = {tol_l, tol_r};
    goal.goal_time_tolerance = rclcpp::Duration::from_seconds(2.0);

    auto goal_handle_future = this->gripper_client->async_send_goal(goal);
    if (goal_handle_future.wait_for(5s) != std::future_status::ready) return false;
    auto goal_handle = goal_handle_future.get();
    if (!goal_handle) return false;
    auto result_future = this->gripper_client->async_get_result(goal_handle);
    return result_future.wait_for(10s) == std::future_status::ready;
}

PickBookBehaviour::~PickBookBehaviour()
{
    this->halt_requested = true;
    if (this->pick_future.valid()) this->pick_future.wait();
}

NodeStatus PickBookBehaviour::onStart()
{
    if (this->pick_future.valid()) this->pick_future.wait();
    this->halt_requested = false;
    this->pick_future = std::async(std::launch::async, [this]() { return this->run_pick(); });
    return NodeStatus::RUNNING;
}

NodeStatus PickBookBehaviour::onRunning()
{
    if (this->pick_future.wait_for(0s) != std::future_status::ready) return NodeStatus::RUNNING;
    return this->pick_future.get();
}

void PickBookBehaviour::onHalted()
{
    this->halt_requested = true;
}

NodeStatus PickBookBehaviour::run_pick()
{
    std::string object = "book_1", robot = "tiago", shelf_name = "bookshelf";
    std::string group = "arm_torso", ee_link = "gripper_grasping_frame", frame = "base_footprint";
    double spine = 0.09, grasp_h = 0.12, approach = 0.21, insert = 0.015;
    double shelf_lift = 0.05, pull_dist = 0.13, back_off = 0.28, lift = 0.05;
    double roll = 0.0, pitch = 0.0, yaw = 0.0, tol = 0.07, open_pos = 0.044, closed_pos = 0.0155;

    this->getInput("object_name", object);
    this->getInput("robot_name", robot);
    this->getInput("shelf_name", shelf_name);
    this->getInput("shelf_width", this->shelf_width);
    this->getInput("shelf_depth", this->shelf_depth);
    this->getInput("shelf_height", this->shelf_height);
    this->getInput("arm_group", group);
    this->getInput("ee_link", ee_link);
    this->getInput("base_frame", frame);
    this->getInput("spine_offset", spine);
    this->getInput("grasp_height", grasp_h);
    this->getInput("approach_distance", approach);
    this->getInput("insert_depth", insert);
    this->getInput("shelf_lift", shelf_lift);
    this->getInput("pull_distance", pull_dist);
    this->getInput("back_off_distance", back_off);
    this->getInput("lift_height", lift);
    this->getInput("grasp_roll", roll);
    this->getInput("grasp_pitch", pitch);
    this->getInput("grasp_yaw", yaw);
    this->getInput("orientation_tolerance", tol);
    this->getInput("gripper_open", open_pos);
    this->getInput("gripper_closed", closed_pos);

    {
        gazebo_msgs::msg::ModelStates::SharedPtr states;
        {
            std::lock_guard<std::mutex> lock(this->mutex);
            states = this->latest_states;
        }
        bool found = false;
        if (states)
        {
            for (size_t i = 0; i < states->name.size(); ++i)
            {
                if (states->name[i] != robot) continue;
                std::lock_guard<std::mutex> lock(this->mutex);
                this->hold_robot = robot;
                this->hold_x = states->pose[i].position.x;
                this->hold_y = states->pose[i].position.y;
                this->hold_yaw = planar_control::yaw_of(states->pose[i]);
                found = true;
            }
        }
        if (!found)
        {
            RCLCPP_ERROR(this->node->get_logger(), "No pose for robot '%s' on /gazebo/model_states", robot.c_str());
            return NodeStatus::FAILURE;
        }
    }
    this->holding = true;
    struct HoldGuard
    {
        std::atomic<bool>& flag;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub;
        ~HoldGuard()
        {
            flag = false;
            if (pub) pub->publish(geometry_msgs::msg::Twist());
        }
    } hold_guard{this->holding, this->cmd_vel_pub};
    if (!this->wait_until_still(robot, 8.0))
    {
        RCLCPP_WARN(this->node->get_logger(), "Robot did not fully settle within 8 s, proceeding");
    }

    geometry_msgs::msg::Point start_pos;
    if (!this->refresh_targets(object, robot, shelf_name, start_pos))
    {
        RCLCPP_ERROR(this->node->get_logger(), "No pose for '%s' or '%s' on /gazebo/model_states",
                     object.c_str(), robot.c_str());
        return NodeStatus::FAILURE;
    }
    RCLCPP_INFO(this->node->get_logger(), "Picking '%s' at (%.2f, %.2f, %.2f) in %s",
                object.c_str(), start_pos.x, start_pos.y, start_pos.z, frame.c_str());

    geometry_msgs::msg::Point world_before;
    this->get_model_world_point(object, world_before);

    if (!this->move_gripper(open_pos))
    {
        RCLCPP_ERROR(this->node->get_logger(), "Pick failed: could not open gripper");
        return NodeStatus::FAILURE;
    }

    struct Attempt { const char* name; double roll, pitch, yaw, tol; };
    const double flipped_roll = roll > 0.0 ? roll - M_PI : roll + M_PI;
    const Attempt attempts[] = {
        { "horizontal grasp", roll, pitch, yaw, tol },
        { "horizontal grasp flipped", flipped_roll, pitch, yaw, tol },
        { "horizontal grasp loose", roll, pitch, yaw, 0.14 },
        { "horizontal grasp flipped loose", flipped_roll, pitch, yaw, 0.14 },
    };

    auto plan_pregrasp = [&](const Attempt& a, double x_off, double z_off) {
        for (int retry = 0; retry < 2 && !this->halt_requested; ++retry)
        {
            geometry_msgs::msg::Point obj;
            if (!this->refresh_targets(object, robot, shelf_name, obj)) return false;
            obj.x += x_off;
            obj.z += z_off;
            if (this->move_arm(group, ee_link, frame, obj, a.roll, a.pitch, a.yaw, a.tol, 5.0)) return true;
            if (this->last_move_error != -4) return false;
            std::this_thread::sleep_for(1500ms);
        }
        return false;
    };

    auto exec_cartesian = [&](const Attempt& a, const geometry_msgs::msg::Point& pt) {
        for (int retry = 0; retry < 2 && !this->halt_requested; ++retry)
        {
            if (this->move_line(group, ee_link, frame, pt, a.roll, a.pitch, a.yaw)) return true;
            if (this->last_move_error != -4) return false;
            std::this_thread::sleep_for(1500ms);
        }
        return false;
    };

    const Attempt* chosen = nullptr;
    double chosen_h = grasp_h;
    for (const auto& a : attempts)
    {
        for (const double extra : {0.0, -0.02, 0.02, -0.04})
        {
            RCLCPP_INFO(this->node->get_logger(), "Planning pre-grasp %.1f cm above book origin (%s)",
                        (grasp_h + extra) * 100.0, a.name);
            if (plan_pregrasp(a, -spine - approach, grasp_h + extra))
            {
                chosen = &a;
                chosen_h = grasp_h + extra;
                break;
            }
        }
        if (chosen) break;
    }

    if (!chosen)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Pick failed: could not reach pre-grasp pose in front of '%s'", object.c_str());
        return NodeStatus::FAILURE;
    }

    geometry_msgs::msg::Point grasp_obj;
    if (!this->refresh_targets(object, robot, shelf_name, grasp_obj))
    {
        RCLCPP_ERROR(this->node->get_logger(), "Pick failed: lost pose of '%s'", object.c_str());
        return NodeStatus::FAILURE;
    }

    geometry_msgs::msg::Point in_target = grasp_obj;
    in_target.x += -spine + insert;
    in_target.z += chosen_h;

    if (!exec_cartesian(*chosen, in_target))
    {
        RCLCPP_ERROR(this->node->get_logger(), "Pick failed: could not slide gripper onto '%s'", object.c_str());
        return NodeStatus::FAILURE;
    }

    if (!this->move_gripper(closed_pos))
    {
        RCLCPP_ERROR(this->node->get_logger(), "Pick failed: could not close gripper");
        return NodeStatus::FAILURE;
    }
    std::this_thread::sleep_for(600ms);

    auto exec_cartesian_pose = [&](const geometry_msgs::msg::Point& pt, double r, double p, double y) {
        for (int retry = 0; retry < 2 && !this->halt_requested; ++retry)
        {
            if (this->move_line(group, ee_link, frame, pt, r, p, y, false)) return true;
            if (this->last_move_error != -4) return false;
            std::this_thread::sleep_for(1500ms);
        }
        return false;
    };

    geometry_msgs::msg::Point lift_in_shelf = in_target;
    lift_in_shelf.x -= 0.02;
    lift_in_shelf.z += shelf_lift;

    struct CradlePose { double roll; double pitch; };
    const CradlePose cradle_options[] = {
        { -1.54, -0.26 },
        { -1.35, -0.24 },
        { -1.15, -0.22 },
    };
    bool cradled = false;
    for (const auto& c : cradle_options)
    {
        if (exec_cartesian_pose(lift_in_shelf, c.roll, c.pitch, chosen->yaw))
        {
            cradled = true;
            break;
        }
    }
    if (!cradled && !exec_cartesian(*chosen, lift_in_shelf))
    {
        RCLCPP_ERROR(this->node->get_logger(), "Pick failed: could not lift '%s' off the shelf", object.c_str());
        return NodeStatus::FAILURE;
    }

    geometry_msgs::msg::Point pulled_target = lift_in_shelf;
    pulled_target.x = in_target.x - pull_dist;
    if (pull_dist > 0.02 && !exec_cartesian(*chosen, pulled_target))
    {
        RCLCPP_WARN(this->node->get_logger(), "Arm pull-back truncated; retreating mobile base directly");
        pulled_target = lift_in_shelf;
    }

    if (back_off > 0.01)
    {
        {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->hold_x -= back_off * std::cos(this->hold_yaw);
            this->hold_y -= back_off * std::sin(this->hold_yaw);
        }
        RCLCPP_INFO(this->node->get_logger(), "Backing base away %.2f m while carrying '%s'", back_off, object.c_str());
        this->wait_until_still(robot, 10.0);
    }

    if (lift > shelf_lift)
    {
        geometry_msgs::msg::Point final_lift = pulled_target;
        final_lift.z = in_target.z + lift;
        if (!exec_cartesian(*chosen, final_lift))
        {
            RCLCPP_WARN(this->node->get_logger(), "Extra lift outside shelf did not complete; checking grasp state");
        }
    }

    std::this_thread::sleep_for(800ms);
    geometry_msgs::msg::Point world_after;
    const bool got_after = this->get_model_world_point(object, world_after);
    const double moved_xy = got_after
        ? std::hypot(world_after.x - world_before.x, world_after.y - world_before.y)
        : 0.0;
    if (!got_after || world_after.z < world_before.z + 0.03 || moved_xy < 0.15)
    {
        RCLCPP_ERROR(this->node->get_logger(),
                     "Pick verification failed for '%s': z %.3f -> %.3f, moved_xy %.3f m",
                     object.c_str(), world_before.z, world_after.z, moved_xy);
        return NodeStatus::FAILURE;
    }

    RCLCPP_INFO(this->node->get_logger(),
                "Successfully grabbed and moved '%s' (z %.3f -> %.3f m, moved %.3f m horizontally)",
                object.c_str(), world_before.z, world_after.z, moved_xy);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(PickBookBehaviour, "PickBookBehaviour");
