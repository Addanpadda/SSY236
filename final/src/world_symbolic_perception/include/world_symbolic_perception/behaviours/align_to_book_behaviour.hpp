#ifndef ALIGN_TO_BOOK_BEHAVIOUR_HPP
#define ALIGN_TO_BOOK_BEHAVIOUR_HPP

#include <chrono>
#include <mutex>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <gazebo_msgs/msg/model_states.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

using namespace BT;

class AlignToBookBehaviour : public StatefulActionNode
{
public:
    AlignToBookBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    static PortsList providedPorts();

    NodeStatus onStart() override;
    NodeStatus onRunning() override;
    void onHalted() override;

private:
    void drive(double vx, double vy, double wz);

    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr model_states_sub;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;
    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr head_client;
    rclcpp::TimerBase::SharedPtr wakeup_timer;

    std::string object_name, shelf_name, robot_name;
    double standoff, safe_clearance, max_speed, timeout_s;

    std::mutex mutex;
    gazebo_msgs::msg::ModelStates::SharedPtr latest_states;
    std::chrono::steady_clock::time_point start_time;
};

#endif
