#ifndef APPROACH_COLOR_BEHAVIOUR_HPP
#define APPROACH_COLOR_BEHAVIOUR_HPP

#include <chrono>
#include <mutex>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <gazebo_msgs/msg/model_states.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "world_symbolic_perception/color_detector.hpp"

using namespace BT;

class ApproachColorBehaviour : public StatefulActionNode
{
public:
    ApproachColorBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    static PortsList providedPorts();

    NodeStatus onStart() override;
    NodeStatus onRunning() override;
    void onHalted() override;

private:
    void on_image(const sensor_msgs::msg::Image::SharedPtr msg);
    void on_model_states(const gazebo_msgs::msg::ModelStates::SharedPtr msg);
    void drive(double linear_x, double angular_z);

    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
    rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr model_states_sub;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr detection_pub;
    rclcpp::TimerBase::SharedPtr wakeup_timer;

    color_detector::ColorRange range;
    double min_area, stop_distance, search_speed, forward_speed, turn_gain, timeout_s;
    std::string target_model, robot_model;

    std::mutex mutex;
    color_detector::Blob latest_blob;
    std::chrono::steady_clock::time_point latest_blob_time;
    std::chrono::steady_clock::time_point last_found_time;
    double last_center_x = 0.0;
    double distance_to_target = -1.0;
    std::chrono::steady_clock::time_point distance_time;
    std::chrono::steady_clock::time_point last_annotate;
    bool running = false;

    std::chrono::steady_clock::time_point start_time;
};

#endif
