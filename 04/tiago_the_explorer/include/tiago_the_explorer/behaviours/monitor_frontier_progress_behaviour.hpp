#ifndef MONITOR_FRONTIER_PROGRESS_BEHAVIOUR_HPP
#define MONITOR_FRONTIER_PROGRESS_BEHAVIOUR_HPP

#include <chrono>
#include <mutex>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

using namespace BT;

/**
 * Non-blocking frontier navigation monitor that allows object perception to tick
 * continuously (4 Hz) while the robot drives toward its active frontier goal.
 * Returns SUCCESS while the robot is still making safe progress toward frontier_goal,
 * and returns FAILURE (requesting a new frontier goal) upon arrival, stall, timeout,
 * or if the frontier cell is newly revealed to be an inflated obstacle.
 */
class MonitorFrontierProgressBehaviour : public SyncActionNode
{
public:
    MonitorFrontierProgressBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    static PortsList providedPorts();

    NodeStatus tick() override;

private:
    void stop_navigation();

    rclcpp::Node::SharedPtr node;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_action_client;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stop_vel_pub;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub;

    std::mutex mutex;
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap;

    bool has_tracked_goal;
    double tracked_x;
    double tracked_y;
    double tracked_yaw;
    double initial_distance_m;
    double best_distance_m;
    std::chrono::steady_clock::time_point goal_start_time;
    std::chrono::steady_clock::time_point last_progress_time;
};

#endif
