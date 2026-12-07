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
 * A stateful behaviour that monitors the robot's pose in TF at 5 Hz, returns
 * RUNNING while the robot is moving toward goal_pose, and cancels the active
 * Nav2 navigation goal as soon as the robot arrives within distance_tolerance_m
 * so it stops cleanly without rotating in place near obstacles.
 */
class CheckGoalReachedBehaviour : public StatefulActionNode
{
public:
    CheckGoalReachedBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * goal_pose (geometry_msgs::msg::PoseStamped)
     *     * distance_tolerance_m (double, default 0.40)
     */
    static PortsList providedPorts();

    NodeStatus onStart() override;
    NodeStatus onRunning() override;
    void onHalted() override;
private:
    NodeStatus check_goal_reached();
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
