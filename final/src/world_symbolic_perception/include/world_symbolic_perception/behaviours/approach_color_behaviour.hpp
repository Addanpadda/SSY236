#ifndef APPROACH_COLOR_BEHAVIOUR_HPP
#define APPROACH_COLOR_BEHAVIOUR_HPP

#include <atomic>
#include <chrono>
#include <mutex>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <gazebo_msgs/msg/model_states.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "world_symbolic_perception/color_detector.hpp"

using namespace BT;

/**
 * Stateful behaviour with a simple colour-following rule:
 *  1. colour not visible in the camera -> rotate on the spot until it is;
 *  2. colour visible                   -> steer so it stays centred and drive forward;
 *  3. closer than stop_distance to the target model (position from Gazebo) -> stop and return SUCCESS.
 * The camera is only used to find and steer towards the colour: the table top leaves the bottom of
 * the image when the robot is close, so the colour coverage cannot tell us when we have arrived.
 * Returns FAILURE if this takes longer than timeout_s.
 */
class ApproachColorBehaviour : public StatefulActionNode
{
public:
    ApproachColorBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Input ports (all optional, see the defaults in the .cpp):
     *  image_topic, cmd_vel_topic, use_learned_classifier (default true: decision tree from learning/;
     *  false: the hue/sat/val range below), hue_min, hue_max (degrees), sat_min, sat_max, val_min, val_max,
     *  The camera image with the detected colour highlighted is published on /table_detection/image (about 5 per second).
     *  min_area (smallest fraction of the image that counts as "seen"),
     *  target_model, robot_model (Gazebo model names), stop_distance (m, horizontal),
     *  search_speed (rad/s), forward_speed (m/s), turn_gain, timeout_s
     */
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

    // Parameters, read in onStart()
    color_detector::ColorRange range;
    std::atomic<bool> use_learned{true};  // learned decision tree (table_tree.hpp) or the hand-tuned range
    double min_area, stop_distance, search_speed, forward_speed, turn_gain, timeout_s;
    std::string target_model, robot_model;

    // Written by the image callback, read by onRunning()
    std::mutex mutex;
    color_detector::Blob latest_blob;
    std::chrono::steady_clock::time_point latest_blob_time;   // when the last image was processed
    std::chrono::steady_clock::time_point last_found_time;    // when the colour was last seen
    double last_center_x = 0.0;                               // horizontal offset when last seen
    double distance_to_target = -1.0;                         // from Gazebo, < 0 = unknown
    std::chrono::steady_clock::time_point distance_time;
    std::chrono::steady_clock::time_point last_annotate;
    bool running = false;

    std::chrono::steady_clock::time_point start_time;
};

#endif
