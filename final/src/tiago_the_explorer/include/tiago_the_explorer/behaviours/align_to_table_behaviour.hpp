#ifndef ALIGN_TO_TABLE_BEHAVIOUR_HPP
#define ALIGN_TO_TABLE_BEHAVIOUR_HPP

#include <chrono>
#include <mutex>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <gazebo_msgs/msg/model_states.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

using namespace BT;

/**
 * Drives the robot (using Gazebo ground-truth poses) to the middle of the nearest edge of a square
 * table, `standoff` metres from the table centre, facing the centre. Approaching an edge instead of a
 * corner means the robot can stand much closer (a corner of a 0.9 m table sticks out 0.65 m from the
 * centre, an edge only 0.46 m). To get there the robot first moves out to `orbit_radius`, then circles
 * the table, then moves in, so the (raised) arm does not sweep over a table corner.
 */
class AlignToTableBehaviour : public StatefulActionNode
{
public:
    AlignToTableBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Input ports: table_name, robot_name (Gazebo model names), standoff (m, table centre to robot
     * centre), orbit_radius (m), max_speed (m/s), cmd_vel_topic, timeout_s, head_tilt (rad, head pitch set
     * when the behaviour starts so that the camera sees the table top; negative = down; NaN = leave the head alone)
     */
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

    std::string table_name, robot_name;
    double standoff, orbit_radius, max_speed, timeout_s;

    std::mutex mutex;
    gazebo_msgs::msg::ModelStates::SharedPtr latest_states;
    std::chrono::steady_clock::time_point start_time;
};

#endif
