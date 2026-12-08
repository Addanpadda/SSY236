#include "tiago_the_explorer/behaviours/check_goal_reached_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <cmath>
#include <limits>

using namespace std::chrono_literals;

/**
 * Sets up the TF2 buffer, /navigate_to_pose action client, zero-velocity publisher,
 * and a 200 ms timer that wakes the Behaviour Tree while this node is RUNNING.
 */
CheckGoalReachedBehaviour::CheckGoalReachedBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: StatefulActionNode(name, conf),
  node(params.nh),
  distance_tolerance_m(0.40),
  best_distance_m(std::numeric_limits<double>::infinity())
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock(), tf2::durationFromSec(30.0));
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);

    this->nav_action_client = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
        this->node, "/navigate_to_pose");
    this->stop_vel_pub = this->node->create_publisher<geometry_msgs::msg::Twist>(
        "/mobile_base_controller/cmd_vel_unstamped", 10);

    this->wakeup_timer = this->node->create_wall_timer(200ms, [this]() {
        if (this->status() == NodeStatus::RUNNING)
        {
            this->emitWakeUpSignal();
        }
    });
}

/**
 * Defines the goal_pose and distance_tolerance_m input ports used to configure
 * arrival detection from XML.
 */
PortsList CheckGoalReachedBehaviour::providedPorts()
{
    return { InputPort<geometry_msgs::msg::PoseStamped>("goal_pose"),
             InputPort<double>("distance_tolerance_m", 0.40, "Distance (in meters) below which the goal is considered reached") };
}

/**
 * Cancels any active Nav2 NavigateToPose goals and sends a zero velocity command
 * so the robot halts cleanly when a patrol leg ends.
 */
void CheckGoalReachedBehaviour::stop_navigation()
{
    if (this->nav_action_client && this->nav_action_client->action_server_is_ready())
    {
        this->nav_action_client->async_cancel_all_goals();
    }
    if (this->stop_vel_pub)
    {
        geometry_msgs::msg::Twist zero_twist;
        this->stop_vel_pub->publish(zero_twist);
    }
}

/**
 * Reads the target goal_pose and tolerance at the start of a patrol leg, resets
 * progress tracking, and runs the first distance check.
 */
NodeStatus CheckGoalReachedBehaviour::onStart()
{
    if (!this->getInput("goal_pose", this->goal_pose))
    {
        RCLCPP_ERROR(this->node->get_logger(), "No goal_pose provided to CheckGoalReachedBehaviour.");
        return NodeStatus::FAILURE;
    }
    this->getInput("distance_tolerance_m", this->distance_tolerance_m);

    this->best_distance_m = std::numeric_limits<double>::infinity();
    this->last_progress_time = std::chrono::steady_clock::now();

    RCLCPP_INFO(this->node->get_logger(),
                "Monitoring robot arrival at (%.2f, %.2f) within %.2f m.",
                this->goal_pose.pose.position.x, this->goal_pose.pose.position.y,
                this->distance_tolerance_m);
    return this->check_goal_reached();
}

/**
 * Continues polling check_goal_reached() on each Behaviour Tree tick until the
 * robot arrives or times out.
 */
NodeStatus CheckGoalReachedBehaviour::onRunning()
{
    return this->check_goal_reached();
}

/**
 * Stops active navigation when this node is interrupted (e.g. by a Timeout
 * decorator expiring).
 */
void CheckGoalReachedBehaviour::onHalted()
{
    RCLCPP_WARN(this->node->get_logger(), "Goal monitoring was halted before the robot reached the goal.");
    this->stop_navigation();
}

/**
 * Looks up base_link in the goal frame, compares the planar distance against
 * distance_tolerance_m (with a near-goal stall guard), and stops Nav2 on arrival.
 */
NodeStatus CheckGoalReachedBehaviour::check_goal_reached()
{
    const std::string goal_frame =
        this->goal_pose.header.frame_id.empty() ? "map" : this->goal_pose.header.frame_id;

    geometry_msgs::msg::TransformStamped robot_transform;
    try
    {
        robot_transform = this->tf_buffer->lookupTransform(goal_frame, "base_link", tf2::TimePointZero);
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_WARN_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 2000,
                             "Could not transform base_link to %s: %s",
                             goal_frame.c_str(), ex.what());
        return NodeStatus::RUNNING;
    }

    const double dx = this->goal_pose.pose.position.x - robot_transform.transform.translation.x;
    const double dy = this->goal_pose.pose.position.y - robot_transform.transform.translation.y;
    const double distance = std::hypot(dx, dy);

    if (distance < this->distance_tolerance_m)
    {
        RCLCPP_INFO(this->node->get_logger(), "Navigation goal reached (distance: %.2f m).", distance);
        this->stop_navigation();
        return NodeStatus::SUCCESS;
    }

    const auto now = std::chrono::steady_clock::now();
    if (distance + 0.04 < this->best_distance_m)
    {
        this->best_distance_m = distance;
        this->last_progress_time = now;
    }
    else if (distance < 0.75 && (now - this->last_progress_time) > 10s)
    {
        RCLCPP_INFO(this->node->get_logger(),
                    "Robot settled near goal at %.2f m without closer progress; stopping spin and completing leg.",
                    distance);
        this->stop_navigation();
        return NodeStatus::SUCCESS;
    }

    RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 1000,
                         "Distance remaining to goal: %.2f m.", distance);
    return NodeStatus::RUNNING;
}

CreateRosNodePlugin(CheckGoalReachedBehaviour, "CheckGoalReachedBehaviour");
