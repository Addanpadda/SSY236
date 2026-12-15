#include "world_symbolic_perception/behaviours/align_to_book_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include "world_symbolic_perception/planar_control.hpp"

#include <cmath>

#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

using namespace std::chrono_literals;
using namespace planar_control;

AlignToBookBehaviour::AlignToBookBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: StatefulActionNode(name, conf), node(params.nh)
{
    std::string cmd_vel_topic = "/mobile_base_controller/cmd_vel_unstamped";
    this->getInput("cmd_vel_topic", cmd_vel_topic);

    this->model_states_sub = this->node->create_subscription<gazebo_msgs::msg::ModelStates>(
        "/gazebo/model_states", 1, [this](const gazebo_msgs::msg::ModelStates::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->latest_states = msg;
        });
    this->head_client = rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
        this->node, "/head_controller/follow_joint_trajectory");
    this->cmd_vel_pub = this->node->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    this->wakeup_timer = this->node->create_wall_timer(100ms, [this]() {
        if (this->status() == NodeStatus::RUNNING) this->emitWakeUpSignal();
    });
}

PortsList AlignToBookBehaviour::providedPorts()
{
    return { InputPort<std::string>("object_name", "book_1", "Gazebo model name of the target book"),
             InputPort<std::string>("shelf_name", "bookshelf", "Gazebo model name of the bookshelf"),
             InputPort<std::string>("robot_name", "tiago", "Gazebo model name of the robot"),
             InputPort<std::string>("cmd_vel_topic", "/mobile_base_controller/cmd_vel_unstamped", "Velocity command topic"),
             InputPort<double>("standoff", 0.83, "Distance in front of the book along the shelf open normal (m)"),
             InputPort<double>("safe_clearance", 0.88, "Minimum front distance maintained while aligning laterally (m)"),
             InputPort<double>("max_speed", 0.15, "Maximum planar speed (m/s)"),
             InputPort<double>("timeout_s", 90.0, "Timeout in seconds"),
             InputPort<double>("head_tilt", -0.25, "Head pitch set at start (rad); NaN leaves head unchanged") };
}

void AlignToBookBehaviour::drive(double vx, double vy, double wz)
{
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = vx;
    cmd.linear.y = vy;
    cmd.angular.z = wz;
    this->cmd_vel_pub->publish(cmd);
}

NodeStatus AlignToBookBehaviour::onStart()
{
    this->object_name = "book_1";
    this->shelf_name = "bookshelf";
    this->robot_name = "tiago";
    this->standoff = 0.83;
    this->safe_clearance = 0.88;
    this->max_speed = 0.15;
    this->timeout_s = 90.0;
    this->getInput("object_name", this->object_name);
    this->getInput("shelf_name", this->shelf_name);
    this->getInput("robot_name", this->robot_name);
    this->getInput("standoff", this->standoff);
    this->getInput("safe_clearance", this->safe_clearance);
    this->getInput("max_speed", this->max_speed);
    this->getInput("timeout_s", this->timeout_s);
    this->start_time = std::chrono::steady_clock::now();

    double head_tilt = -0.25;
    this->getInput("head_tilt", head_tilt);
    if (!std::isnan(head_tilt) && this->head_client->action_server_is_ready())
    {
        control_msgs::action::FollowJointTrajectory::Goal goal;
        goal.trajectory.joint_names = {"head_1_joint", "head_2_joint"};
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = {0.0, head_tilt};
        point.time_from_start = rclcpp::Duration::from_seconds(2.0);
        goal.trajectory.points.push_back(point);
        this->head_client->async_send_goal(goal);
    }
    RCLCPP_INFO(this->node->get_logger(), "Aligning in front of '%s' on '%s' at %.2f m standoff",
                this->object_name.c_str(), this->shelf_name.c_str(), this->standoff);
    return NodeStatus::RUNNING;
}

NodeStatus AlignToBookBehaviour::onRunning()
{
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - this->start_time).count() > this->timeout_s)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Timed out while aligning in front of '%s'", this->object_name.c_str());
        this->onHalted();
        return NodeStatus::FAILURE;
    }

    gazebo_msgs::msg::ModelStates::SharedPtr states;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        states = this->latest_states;
    }
    if (!states) return NodeStatus::RUNNING;

    int obj_idx = -1, shelf_idx = -1, robot_idx = -1;
    for (size_t i = 0; i < states->name.size(); ++i)
    {
        if (states->name[i] == this->object_name) obj_idx = static_cast<int>(i);
        if (states->name[i] == this->shelf_name) shelf_idx = static_cast<int>(i);
        if (states->name[i] == this->robot_name) robot_idx = static_cast<int>(i);
    }
    if (obj_idx < 0 || robot_idx < 0)
    {
        RCLCPP_ERROR(this->node->get_logger(), "No pose for '%s' or '%s' on /gazebo/model_states",
                     this->object_name.c_str(), this->robot_name.c_str());
        this->onHalted();
        return NodeStatus::FAILURE;
    }

    const auto& obj = states->pose[obj_idx];
    const auto& robot = states->pose[robot_idx];
    const double shelf_yaw = shelf_idx >= 0 ? yaw_of(states->pose[shelf_idx]) : yaw_of(obj);
    const double robot_yaw = yaw_of(robot);

    const double front_dir = shelf_yaw - M_PI / 2.0;
    const double fx = std::cos(front_dir), fy = std::sin(front_dir);
    const double tx = -fy, ty = fx;

    const double dx = robot.position.x - obj.position.x;
    const double dy = robot.position.y - obj.position.y;
    const double d_front = dx * fx + dy * fy;
    const double d_lat = dx * tx + dy * ty;

    const double target_front = std::fabs(d_lat) > 0.06
        ? std::max(this->standoff, this->safe_clearance)
        : this->standoff;

    const double v_front = clip(1.1 * (target_front - d_front), this->max_speed);
    const double v_lat = (d_front > this->standoff - 0.15)
        ? clip(-1.1 * d_lat, this->max_speed)
        : 0.0;

    const double wx = v_front * fx + v_lat * tx;
    const double wy = v_front * fy + v_lat * ty;

    const double yaw_goal = wrap_angle(front_dir + M_PI);
    const double yaw_err = wrap_angle(yaw_goal - robot_yaw);
    const double wz = clip(1.2 * yaw_err, 0.4);

    if (std::fabs(d_lat) < 0.01 && std::fabs(d_front - this->standoff) < 0.02 && std::fabs(yaw_err) < 0.02)
    {
        RCLCPP_INFO(this->node->get_logger(), "Aligned with '%s': front %.2f m, lateral %.3f m, yaw err %.3f rad",
                    this->object_name.c_str(), d_front, d_lat, yaw_err);
        this->onHalted();
        return NodeStatus::SUCCESS;
    }

    double bx, by;
    world_to_base(wx, wy, robot_yaw, bx, by);
    this->drive(bx, by, wz);
    RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 1000,
                         "Aligning to '%s': front %.2f m (goal %.2f), lateral %.2f m, yaw err %.2f rad",
                         this->object_name.c_str(), d_front, this->standoff, d_lat, yaw_err);
    return NodeStatus::RUNNING;
}

void AlignToBookBehaviour::onHalted()
{
    this->drive(0.0, 0.0, 0.0);
}

CreateRosNodePlugin(AlignToBookBehaviour, "AlignToBookBehaviour");
