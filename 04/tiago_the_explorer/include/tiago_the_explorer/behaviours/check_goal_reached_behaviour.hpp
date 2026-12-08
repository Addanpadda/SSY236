#ifndef CHECK_GOAL_REACHED_BEHAVIOUR_HPP
#define CHECK_GOAL_REACHED_BEHAVIOUR_HPP

#include <chrono>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>

using namespace BT;

/**
 * Stateful behaviour that monitors the robot's live TF distance to goal_pose at 5 Hz,
 * returning RUNNING while en route and cancelling the active Nav2 goal with SUCCESS
 * once the robot arrives within distance_tolerance_m.
 */
class CheckGoalReachedBehaviour : public StatefulActionNode
{
public:
    /**
     * Initialises the TF2 listener, Nav2 action client, zero-velocity publisher,
     * and 200 ms wake-up timer for responsive arrival checks.
     */
    CheckGoalReachedBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Declares the goal_pose and distance_tolerance_m input ports exposed to
     * the Behaviour Tree XML.
     */
    static PortsList providedPorts();

    /**
     * Captures goal_pose and distance_tolerance_m when monitoring begins and
     * performs the initial arrival check.
     */
    NodeStatus onStart() override;

    /**
     * Re-evaluates the robot's distance to goal_pose on each subsequent tick
     * while navigation is in progress.
     */
    NodeStatus onRunning() override;

    /**
     * Cancels active Nav2 navigation cleanly if the parent Timeout decorator
     * or Behaviour Tree halts this node.
     */
    void onHalted() override;

private:
    /**
     * Computes the 2D Euclidean distance between base_link and goal_pose in TF,
     * returning SUCCESS upon arrival (or near-goal stall) and RUNNING otherwise.
     */
    NodeStatus check_goal_reached();

    /**
     * Cancels active goals on /navigate_to_pose and publishes a zero Twist so
     * TIAGo stops immediately without spinning in place near obstacles.
     */
    void stop_navigation();

    rclcpp::Node::SharedPtr node;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_action_client;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stop_vel_pub;
    rclcpp::TimerBase::SharedPtr wakeup_timer;

    geometry_msgs::msg::PoseStamped goal_pose;
    double distance_tolerance_m;
    double best_distance_m;
    std::chrono::steady_clock::time_point last_progress_time;
};

#endif
