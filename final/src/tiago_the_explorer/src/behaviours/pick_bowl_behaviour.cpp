#include "tiago_the_explorer/behaviours/pick_bowl_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include "tiago_the_explorer/planar_control.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/time.h>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

using namespace std::chrono_literals;

PickBowlBehaviour::PickBowlBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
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
    // Station keeping: drive the base back to where it was when the pick started (Gazebo ground truth)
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
        geometry_msgs::msg::Twist cmd;  // zero unless we can see where the robot is
        if (states)
        {
            for (size_t i = 0; i < states->name.size(); ++i)
            {
                if (states->name[i] != robot) continue;
                const double yaw = planar_control::yaw_of(states->pose[i]);
                const double wx = planar_control::clip(2.5 * (gx - states->pose[i].position.x), 0.15);
                const double wy = planar_control::clip(2.5 * (gy - states->pose[i].position.y), 0.15);
                planar_control::world_to_base(wx, wy, yaw, cmd.linear.x, cmd.linear.y);
                cmd.angular.z = planar_control::clip(2.0 * planar_control::wrap_angle(gyaw - yaw), 0.3);
            }
        }
        this->cmd_vel_pub->publish(cmd);
    });
}

bool PickBowlBehaviour::wait_until_still(const std::string& robot, double timeout_s)
{
    const auto start = std::chrono::steady_clock::now();
    auto still_since = start;
    bool was_still = false;
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < timeout_s && !this->halt_requested)
    {
        gazebo_msgs::msg::ModelStates::SharedPtr states;
        {
            std::lock_guard<std::mutex> lock(this->mutex);
            states = this->latest_states;
        }
        double speed = 1e9;
        if (states)
        {
            for (size_t i = 0; i < states->name.size() && i < states->twist.size(); ++i)
            {
                if (states->name[i] == robot) speed = std::hypot(states->twist[i].linear.x, states->twist[i].linear.y);
            }
        }
        const auto now = std::chrono::steady_clock::now();
        if (speed < 0.02)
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

bool PickBowlBehaviour::get_model_world_z(const std::string& model, double& z)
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
            z = states->pose[i].position.z;
            return true;
        }
    }
    return false;
}

bool PickBowlBehaviour::refresh_targets(const std::string& object, const std::string& robot, const std::string& table_name,
                                        geometry_msgs::msg::Point& object_pos)
{
    if (!this->get_object_in_base_frame(object, robot, object_pos)) return false;

    // Table top as an obstacle: a thin box whose top surface is level with the bottom of the object
    this->table_pose.reset();
    geometry_msgs::msg::Point table_pos;
    double table_yaw = 0.0;
    if (!table_name.empty() && this->get_object_in_base_frame(table_name, robot, table_pos, &table_yaw))
    {
        geometry_msgs::msg::Pose pose;
        pose.position.x = table_pos.x;
        pose.position.y = table_pos.y;
        pose.position.z = object_pos.z - 0.025;  // 0.04 m thick box, top 5 mm below the object's origin
        pose.orientation.z = std::sin(table_yaw / 2.0);
        pose.orientation.w = std::cos(table_yaw / 2.0);
        this->table_pose = pose;
    }
    return true;
}

PortsList PickBowlBehaviour::providedPorts()
{
    return { InputPort<std::string>("object_name", "bowl", "Gazebo model name of the object to pick"),
             InputPort<std::string>("robot_name", "tiago", "Gazebo model name of the robot"),
             InputPort<std::string>("table_name", "cafe_table", "Gazebo model name of the table (empty = do not add a table obstacle)"),
             InputPort<double>("table_size", 0.92, "Edge length of the square table top (m)"),
             InputPort<std::string>("arm_group", "arm_torso", "MoveIt planning group"),
             InputPort<std::string>("ee_link", "gripper_grasping_frame", "End effector link that is moved to the target"),
             InputPort<std::string>("base_frame", "base_footprint", "Frame the targets are given in"),
             InputPort<double>("rim_offset", 0.095, "Distance from the object's centre to the near rim that is grasped (m)"),
             InputPort<double>("grasp_height", 0.06, "Height of the gripper's centre above the object's model origin (m); the open fingers then straddle the rim, the lower one just above the table; the hand is planned 4-8 cm higher and lowered to this height with a straight move"),
             InputPort<double>("approach_distance", 0.12, "How far in front of the rim the gripper starts its straight move in (m)"),
             InputPort<double>("insert_depth", 0.03, "How far past the rim's outer edge the gripper moves in before closing (m)"),
             InputPort<double>("lift_height", 0.10, "How far the object is lifted (m)"),
             InputPort<double>("grasp_roll", 1.5708, "End effector roll in the base frame (rad); pi/2 = fingers close vertically (the TIAGo tool x axis points out of the gripper, y is the closing direction)"),
             InputPort<double>("grasp_pitch", 0.0, "End effector pitch in the base frame (rad); 0 = gripper pointing forward, horizontal"),
             InputPort<double>("grasp_yaw", 0.0, "End effector yaw in the base frame (rad)"),
             InputPort<double>("orientation_tolerance", 0.12, "Allowed tilt of the end effector (rad); keep it small so the fingertips do not swing sideways"),
             InputPort<double>("gripper_open", 0.044, "Finger joint position when open (m)"),
             InputPort<double>("gripper_closed", 0.0, "Finger joint position when closed (m)") };
}

bool PickBowlBehaviour::get_object_in_base_frame(const std::string& object, const std::string& robot, geometry_msgs::msg::Point& out,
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
        if (states->name[i] == robot) robot_idx = i;
        if (states->name[i] == object) object_idx = i;
    }
    if (robot_idx < 0 || object_idx < 0) return false;

    const auto& r = states->pose[robot_idx];
    const auto& o = states->pose[object_idx];
    const double yaw = std::atan2(2.0 * (r.orientation.w * r.orientation.z + r.orientation.x * r.orientation.y),
                                  1.0 - 2.0 * (r.orientation.y * r.orientation.y + r.orientation.z * r.orientation.z));
    const double dx = o.position.x - r.position.x, dy = o.position.y - r.position.y;
    out.x = std::cos(yaw) * dx + std::sin(yaw) * dy;
    out.y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    out.z = o.position.z - r.position.z;  // assumes the robot model origin is on the ground
    if (relative_yaw)
    {
        const double object_yaw = std::atan2(2.0 * (o.orientation.w * o.orientation.z + o.orientation.x * o.orientation.y),
                                             1.0 - 2.0 * (o.orientation.y * o.orientation.y + o.orientation.z * o.orientation.z));
        *relative_yaw = object_yaw - yaw;
    }
    return true;
}

bool PickBowlBehaviour::move_arm(const std::string& group, const std::string& ee_link, const std::string& frame,
                                 const geometry_msgs::msg::Point& target, double roll, double pitch, double yaw, double tolerance,
                                 double planning_time)
{
    if (!this->move_client->wait_for_action_server(5s))
    {
        RCLCPP_ERROR(this->node->get_logger(), "MoveIt action /move_action not available. Was the stack launched with moveit:=True?");
        this->last_move_error = -100;
        return false;
    }
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);

    moveit_msgs::action::MoveGroup::Goal goal;
    auto& req = goal.request;
    req.group_name = group;
    req.num_planning_attempts = 5;
    req.allowed_planning_time = planning_time;
    req.max_velocity_scaling_factor = 0.3;
    req.max_acceleration_scaling_factor = 0.3;
    req.start_state.is_diff = true;  // empty diff = start from the current state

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
    // x and y are rotations about the horizontal axes (tilting the hand), which would move the fingertips
    // sideways, so they get the tight tolerance; z is a turn about the vertical axis and may be looser
    ori.absolute_x_axis_tolerance = tolerance;
    ori.absolute_y_axis_tolerance = tolerance;
    ori.absolute_z_axis_tolerance = std::max(tolerance, 0.3);
    ori.weight = 1.0;
    constraints.orientation_constraints.push_back(ori);

    req.goal_constraints.push_back(constraints);
    if (this->table_pose)
    {
        // Tell MoveIt about the table top, otherwise it happily plans the arm through it
        moveit_msgs::msg::CollisionObject table;
        table.header.frame_id = frame;
        table.id = "table_top";
        shape_msgs::msg::SolidPrimitive box;
        box.type = shape_msgs::msg::SolidPrimitive::BOX;
        box.dimensions = {this->table_size, this->table_size, 0.04};
        table.primitives.push_back(box);
        table.primitive_poses.push_back(*this->table_pose);
        table.operation = moveit_msgs::msg::CollisionObject::ADD;
        goal.planning_options.planning_scene_diff.world.collision_objects.push_back(table);
    }
    if (this->avoid_bowl)
    {
        // Keep the arm from sweeping through (and pushing) the bowl while getting in front of it
        moveit_msgs::msg::CollisionObject bowl;
        bowl.header.frame_id = frame;
        bowl.id = "bowl_obstacle";
        shape_msgs::msg::SolidPrimitive cyl;
        cyl.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
        cyl.dimensions = {0.05, 0.10};  // height, radius (a little more than the rim)
        bowl.primitives.push_back(cyl);
        geometry_msgs::msg::Pose p;
        p.position = *this->avoid_bowl;
        p.position.z += 0.025;
        p.orientation.w = 1.0;
        bowl.primitive_poses.push_back(p);
        bowl.operation = moveit_msgs::msg::CollisionObject::ADD;
        goal.planning_options.planning_scene_diff.world.collision_objects.push_back(bowl);
    }
    goal.planning_options.plan_only = false;
    goal.planning_options.planning_scene_diff.is_diff = true;
    goal.planning_options.planning_scene_diff.robot_state.is_diff = true;

    // The node is spun by the tree executor's executor, so we can just wait on the futures here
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
        RCLCPP_ERROR(this->node->get_logger(), "MoveIt could not move the arm to (%.2f, %.2f, %.2f), error code %d",
                     target.x, target.y, target.z, result.result ? result.result->error_code.val : 0);
        return false;
    }
    return true;
}

bool PickBowlBehaviour::move_line(const std::string& group, const std::string& ee_link, const std::string& frame,
                                  const geometry_msgs::msg::Point& target, double roll, double pitch, double yaw)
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
    try
    {
        // Keep the hand exactly as it is (the planned pose is only approximately the nominal one), so the
        // straight move is a pure translation that stays close to the current arm configuration
        const auto tf = this->tf_buffer->lookupTransform(frame, ee_link, tf2::TimePointZero);
        wp.orientation = tf.transform.rotation;
        RCLCPP_INFO(this->node->get_logger(), "Hand at (%.3f, %.3f, %.3f), moving straight to (%.3f, %.3f, %.3f)",
                    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z,
                    target.x, target.y, target.z);
    }
    catch (const std::exception& e)
    {
        RCLCPP_WARN(this->node->get_logger(), "Cannot read the hand pose (%s), using the nominal orientation", e.what());
    }
    req->waypoints.push_back(wp);
    req->max_step = 0.01;
    req->jump_threshold = 0.0;
    req->avoid_collisions = false;  // the fingers are supposed to end up around the rim

    auto response_future = this->cartesian_client->async_send_request(req);
    if (response_future.wait_for(10s) != std::future_status::ready) return false;
    const auto response = response_future.get();
    if (response->fraction < 0.95)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Only %.0f%% of the straight line to (%.2f, %.2f, %.2f) could be planned",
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
        RCLCPP_ERROR(this->node->get_logger(), "Could not execute the straight move to (%.2f, %.2f, %.2f), error code %d",
                     target.x, target.y, target.z, this->last_move_error);
        return false;
    }
    return true;
}

bool PickBowlBehaviour::move_gripper(double position)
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

    auto goal_handle_future = this->gripper_client->async_send_goal(goal);
    if (goal_handle_future.wait_for(5s) != std::future_status::ready) return false;
    auto goal_handle = goal_handle_future.get();
    if (!goal_handle) return false;
    auto result_future = this->gripper_client->async_get_result(goal_handle);
    // Closing on an object never reaches the commanded position, so the result is not checked
    return result_future.wait_for(10s) == std::future_status::ready;
}

PickBowlBehaviour::~PickBowlBehaviour()
{
    this->halt_requested = true;
    if (this->pick_future.valid()) this->pick_future.wait();
}

NodeStatus PickBowlBehaviour::onStart()
{
    if (this->pick_future.valid()) this->pick_future.wait();  // an earlier, halted pick may still be winding down
    this->halt_requested = false;
    this->pick_future = std::async(std::launch::async, [this]() { return this->run_pick(); });
    return NodeStatus::RUNNING;
}

NodeStatus PickBowlBehaviour::onRunning()
{
    if (this->pick_future.wait_for(0s) != std::future_status::ready) return NodeStatus::RUNNING;
    return this->pick_future.get();
}

void PickBowlBehaviour::onHalted()
{
    // The pick stops at its next step; the base is released and the arm is left where it is
    this->halt_requested = true;
}

NodeStatus PickBowlBehaviour::run_pick()
{
    std::string object = "bowl", robot = "tiago", group = "arm_torso", ee_link = "gripper_grasping_frame", frame = "base_footprint";
    double rim = 0.095, grasp_h = 0.06, approach = 0.12, insert = 0.03, lift = 0.10;
    double roll = 1.5708, pitch = 0.0, yaw = 0.0, tol = 0.12, open_pos = 0.044, closed_pos = 0.0;
    this->getInput("object_name", object);
    this->getInput("robot_name", robot);
    std::string table_name = "cafe_table";
    this->getInput("table_name", table_name);
    this->getInput("table_size", this->table_size);
    this->getInput("arm_group", group);
    this->getInput("ee_link", ee_link);
    this->getInput("base_frame", frame);
    this->getInput("rim_offset", rim);
    this->getInput("grasp_height", grasp_h);
    this->getInput("approach_distance", approach);
    this->getInput("insert_depth", insert);
    this->getInput("lift_height", lift);
    this->getInput("grasp_roll", roll);
    this->getInput("grasp_pitch", pitch);
    this->getInput("grasp_yaw", yaw);
    this->getInput("orientation_tolerance", tol);
    this->getInput("gripper_open", open_pos);
    this->getInput("gripper_closed", closed_pos);

    // Hold the base at the pose it has now for the whole pick, and wait until it has stopped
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
    struct HoldGuard { std::atomic<bool>& flag; ~HoldGuard() { flag = false; } } hold_guard{this->holding};
    if (!this->wait_until_still(robot, 8.0))
    {
        RCLCPP_WARN(this->node->get_logger(), "The robot is still moving after 8 s, picking anyway");
    }

    geometry_msgs::msg::Point start_pos;
    if (!this->refresh_targets(object, robot, table_name, start_pos))
    {
        RCLCPP_ERROR(this->node->get_logger(), "No pose for '%s' (or robot '%s') on /gazebo/model_states", object.c_str(), robot.c_str());
        return NodeStatus::FAILURE;
    }
    RCLCPP_INFO(this->node->get_logger(), "Picking '%s' at (%.2f, %.2f, %.2f) in %s", object.c_str(),
                start_pos.x, start_pos.y, start_pos.z, frame.c_str());
    if (this->table_pose)
    {
        RCLCPP_INFO(this->node->get_logger(), "Adding table '%s' as an obstacle at (%.2f, %.2f), top at z = %.2f",
                    table_name.c_str(), this->table_pose->position.x, this->table_pose->position.y, start_pos.z - 0.005);
    }
    else
    {
        RCLCPP_WARN(this->node->get_logger(), "No table obstacle added (model '%s' not found), MoveIt may plan through the table", table_name.c_str());
    }

    double object_z_before = 0.0;
    this->get_model_world_z(object, object_z_before);

    struct Attempt { const char* name; double roll, pitch, yaw, tol; };

    // Moves the gripper to a point `x_off` in front of the object's centre (negative = towards the robot) and
    // `height` above the object's origin. The object pose is re-read first (the base may have moved a little
    // since the last step). A move that fails during execution (error -4) is retried once, because MoveIt
    // rejects a plan if the arm was still settling when it was made; a planning failure is not retried.
    auto move_to = [&](const Attempt& a, double x_off, double height, double planning_time, bool straight = false) {
        for (int attempt = 0; attempt < 2 && !this->halt_requested; ++attempt)
        {
            geometry_msgs::msg::Point obj;
            if (!this->refresh_targets(object, robot, table_name, obj)) return false;
            const double drift = std::hypot(obj.x - start_pos.x, obj.y - start_pos.y);
            if (drift > 0.03)
            {
                RCLCPP_WARN(this->node->get_logger(), "The base has moved %.2f m since the pick started (object now at %.2f, %.2f)",
                            drift, obj.x, obj.y);
            }
            obj.x += x_off;
            obj.z += height;
            if (straight)
            {
                // Straight line from wherever the hand is now: no free planning, so no swinging into the bowl
                if (this->move_line(group, ee_link, frame, obj, a.roll, a.pitch, a.yaw)) return true;
            }
            else
            {
                this->avoid_bowl = obj;  // obj is the bowl's origin here, before the offsets above are applied
                this->avoid_bowl->x -= x_off;
                this->avoid_bowl->z -= height;
                const bool ok = this->move_arm(group, ee_link, frame, obj, a.roll, a.pitch, a.yaw, a.tol, planning_time);
                this->avoid_bowl.reset();
                if (ok) return true;
            }
            if (this->last_move_error != -4) return false;  // not an execution problem, retrying will not help
            std::this_thread::sleep_for(1500ms);
        }
        return false;
    };

    // The plate is caught from the side: the hand points forward at table height with the fingers closing
    // vertically (the lower finger goes under the flared rim, the upper one over it), moves straight in
    // until the rim is between the fingers, closes, and lifts.
    if (!this->move_gripper(open_pos))
    {
        RCLCPP_ERROR(this->node->get_logger(), "Pick failed: could not open the gripper");
        return NodeStatus::FAILURE;
    }
    const double flipped_roll = roll > 0.0 ? roll - M_PI : roll + M_PI;  // same pose with the fingers swapped
    const Attempt attempts[] = {
        { "preferred orientation", roll, pitch, yaw, tol },
        { "fingers swapped", flipped_roll, pitch, yaw, tol },
        { "preferred orientation, loose tolerance", roll, pitch, yaw, 0.5 },
        { "position only", 0.0, 0.0, 0.0, 3.1416 },
    };

    // 1. Get in front of the rim. MoveIt will not plan the open fingers down to table height (the lower finger
    //    would touch the table box), so plan a little higher and then 2. lower the hand straight down (a
    //    Cartesian move, which does not check collisions) until the lower finger is just above the table.
    const Attempt* chosen = nullptr;
    for (const auto& a : attempts)
    {
        for (const double extra : {0.04, 0.06, 0.08})
        {
            RCLCPP_INFO(this->node->get_logger(), "Moving in front of the rim at %.1f cm above the object's origin with %s",
                        (grasp_h + extra) * 100.0, a.name);
            if (move_to(a, -rim - approach, grasp_h + extra, 3.0))
            {
                chosen = &a;
                break;
            }
        }
        if (chosen) break;
    }

    // The lower finger is `open_pos` below the hand's centre and the table top is 5 mm below the object's origin, so
    // the hand must stay a little above open_pos - 5 mm, otherwise the finger is pushed into the table
    // (the straight moves do not check for collisions)
    const double min_height = open_pos + 0.015;
    if (grasp_h < min_height)
    {
        RCLCPP_WARN(this->node->get_logger(), "grasp_height %.3f m would put the lower finger into the table, using %.3f m", grasp_h, min_height);
    }
    const double height = std::max(grasp_h, min_height);
    const char* failed = nullptr;
    if (!chosen) failed = "move in front of the rim";
    if (!failed)
    {
        RCLCPP_INFO(this->node->get_logger(), "Lowering the hand to %.1f cm above the object's origin", height * 100.0);
        if (!move_to(*chosen, -rim - approach, height, 4.0, true)) failed = "lower the gripper to table height";
    }
    // 3. Straight in over the rim, 4. close, 5. lift
    if (!failed && !move_to(*chosen, -rim + insert, height, 4.0, true)) failed = "slide the gripper onto the rim";
    if (!failed && !this->move_gripper(closed_pos)) failed = "close the gripper";
    if (!failed && !move_to(*chosen, -rim + insert, height + lift, 5.0, true)) failed = "lift the object";

    // Check that the object really came along: it must now be well above where it was
    if (!failed)
    {
        std::this_thread::sleep_for(1000ms);
        double z_after = 0.0;
        if (!this->get_model_world_z(object, z_after) || z_after < object_z_before + 0.05)
        {
            RCLCPP_ERROR(this->node->get_logger(), "The gripper closed but '%s' did not come with it (z %.2f -> %.2f)",
                         object.c_str(), object_z_before, z_after);
            return NodeStatus::FAILURE;
        }
    }

    if (failed)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Pick failed: could not %s", failed);
        return NodeStatus::FAILURE;
    }
    RCLCPP_INFO(this->node->get_logger(), "Picked up '%s'", object.c_str());
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(PickBowlBehaviour, "PickBowlBehaviour");
