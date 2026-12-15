#include "tiago_the_explorer/behaviours/align_to_table_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include "tiago_the_explorer/planar_control.hpp"

#include <cmath>

#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

using namespace std::chrono_literals;
using namespace planar_control;

AlignToTableBehaviour::AlignToTableBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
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

PortsList AlignToTableBehaviour::providedPorts()
{
    return { InputPort<std::string>("table_name", "cafe_table", "Gazebo model name of the table"),
             InputPort<std::string>("robot_name", "tiago", "Gazebo model name of the robot"),
             InputPort<std::string>("cmd_vel_topic", "/mobile_base_controller/cmd_vel_unstamped", "Velocity command topic"),
             InputPort<double>("standoff", 0.75, "Distance from the table centre to the robot centre at the edge (m)"),
             InputPort<double>("orbit_radius", 1.10, "Distance from the table centre while circling the table (m)"),
             InputPort<double>("max_speed", 0.12, "Maximum speed (m/s)"),
             InputPort<double>("timeout_s", 90.0, "Give up (FAILURE) after this many seconds"),
             InputPort<double>("head_tilt", -0.6, "Head pitch (rad) set at the start so the camera sees the table top; negative = down, NaN = do not move the head") };
}

void AlignToTableBehaviour::drive(double vx, double vy, double wz)
{
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = vx;
    cmd.linear.y = vy;
    cmd.angular.z = wz;
    this->cmd_vel_pub->publish(cmd);
}

NodeStatus AlignToTableBehaviour::onStart()
{
    this->table_name = "cafe_table"; this->robot_name = "tiago";
    this->standoff = 0.75; this->orbit_radius = 1.10; this->max_speed = 0.12; this->timeout_s = 90.0;
    this->getInput("table_name", this->table_name);
    this->getInput("robot_name", this->robot_name);
    this->getInput("standoff", this->standoff);
    this->getInput("orbit_radius", this->orbit_radius);
    this->getInput("max_speed", this->max_speed);
    this->getInput("timeout_s", this->timeout_s);
    this->start_time = std::chrono::steady_clock::now();
    double head_tilt = -0.6;
    this->getInput("head_tilt", head_tilt);
    if (!std::isnan(head_tilt) && this->head_client->action_server_is_ready())
    {
        // Look down at the table top; fire and forget, the base moves meanwhile
        control_msgs::action::FollowJointTrajectory::Goal goal;
        goal.trajectory.joint_names = {"head_1_joint", "head_2_joint"};
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = {0.0, head_tilt};
        point.time_from_start = rclcpp::Duration::from_seconds(2.0);
        goal.trajectory.points.push_back(point);
        this->head_client->async_send_goal(goal);
    }
    RCLCPP_INFO(this->node->get_logger(), "Moving to the middle of the nearest edge of '%s'", this->table_name.c_str());
    return NodeStatus::RUNNING;
}

NodeStatus AlignToTableBehaviour::onRunning()
{
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - this->start_time).count() > this->timeout_s)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Timed out while moving to the table edge");
        this->onHalted();
        return NodeStatus::FAILURE;
    }

    gazebo_msgs::msg::ModelStates::SharedPtr states;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        states = this->latest_states;
    }
    if (!states) return NodeStatus::RUNNING;
    int table_idx = -1, robot_idx = -1;
    for (size_t i = 0; i < states->name.size(); ++i)
    {
        if (states->name[i] == this->table_name) table_idx = i;
        if (states->name[i] == this->robot_name) robot_idx = i;
    }
    if (table_idx < 0 || robot_idx < 0)
    {
        RCLCPP_ERROR(this->node->get_logger(), "No pose for '%s' or '%s' on /gazebo/model_states", this->table_name.c_str(), this->robot_name.c_str());
        this->onHalted();
        return NodeStatus::FAILURE;
    }

    const auto& table = states->pose[table_idx];
    const auto& robot = states->pose[robot_idx];
    const double table_yaw = yaw_of(table);
    const double robot_yaw = yaw_of(robot);

    // Robot position in polar coordinates around the table centre
    const double dx = robot.position.x - table.position.x, dy = robot.position.y - table.position.y;
    const double r = std::hypot(dx, dy);
    const double theta = std::atan2(dy, dx);

    // The edge to go to: the one of the four edge-middle directions closest to where we are
    double best_diff = 1e9;
    for (int k = 0; k < 4; ++k)
    {
        const double candidate = table_yaw + k * M_PI / 2.0;
        const double diff = wrap_angle(candidate - theta);
        if (std::fabs(diff) < std::fabs(best_diff)) best_diff = diff;
    }
    const double d_theta = best_diff;  // signed angle still to go around the table
    const double arc = r * d_theta;    // ... as a distance along the circle

    // World-frame velocity as a radial part (away from the table centre) and a tangential part
    double v_r, v_t = 0.0;
    if (std::fabs(arc) > 0.04)
    {
        // Not at the edge yet: first move out to the orbit radius, then circle the table
        v_r = clip(1.0 * (this->orbit_radius - r), this->max_speed);
        if (r > this->orbit_radius - 0.12) v_t = clip(std::copysign(std::max(0.5 * std::fabs(arc), 0.04), arc), this->max_speed);
    }
    else
    {
        // At the right edge: move in to the standoff distance, keeping the sideways position
        v_r = clip(1.0 * (this->standoff - r), this->max_speed);
        v_t = clip(1.0 * arc, this->max_speed);
    }
    const double wx = v_r * std::cos(theta) - v_t * std::sin(theta);
    const double wy = v_r * std::sin(theta) + v_t * std::cos(theta);

    // Always face the table centre
    const double yaw_goal = std::atan2(-dy, -dx);
    const double yaw_err = wrap_angle(yaw_goal - robot_yaw);
    const double wz = clip(1.0 * yaw_err, 0.4);

    if (std::fabs(arc) < 0.03 && std::fabs(r - this->standoff) < 0.03 && std::fabs(yaw_err) < 0.05)
    {
        RCLCPP_INFO(this->node->get_logger(), "At the table edge: %.2f m from the table centre", r);
        this->onHalted();
        return NodeStatus::SUCCESS;
    }

    double bx, by;
    world_to_base(wx, wy, robot_yaw, bx, by);
    this->drive(bx, by, wz);
    RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 1000,
                         "Moving to the table edge: %.2f m from the centre (goal %.2f), %.2f m along the table to go, heading error %.2f rad",
                         r, this->standoff, arc, yaw_err);
    return NodeStatus::RUNNING;
}

void AlignToTableBehaviour::onHalted()
{
    this->drive(0.0, 0.0, 0.0);
}

CreateRosNodePlugin(AlignToTableBehaviour, "AlignToTableBehaviour");
