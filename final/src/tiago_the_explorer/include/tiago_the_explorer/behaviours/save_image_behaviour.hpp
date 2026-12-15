#ifndef SAVE_IMAGE_BEHAVIOUR_HPP
#define SAVE_IMAGE_BEHAVIOUR_HPP

#include <chrono>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

using namespace BT;

/**
 * A behaviour that writes a sensor_msgs/Image from the blackboard to disk as a PNG file.
 * Supports the encodings rgb8, bgr8, rgba8, bgra8 and mono8.
 */
class SaveImageBehaviour : public SyncActionNode
{
public:
    SaveImageBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * image (sensor_msgs::msg::Image): the image to save
     *     * output_dir (std::string): directory to save into (created if missing)
     *     * filename (std::string): file name used for every save; the file is overwritten
     *     * keep_history (bool): if true, the image is saved as <stamp>.png instead of
     *       overwriting <filename>, so that every saved image is kept
     *     * min_period_s (double): save at most once per this many seconds (other ticks are skipped)
     *     * annotate (bool): draw the detection of the table colour into the saved image (matching pixels
     *       tinted magenta, bounding box, steering line); hue_min/hue_max (degrees), sat_min/sat_max,
     *       val_min/val_max (0-1) define the colour, with the same defaults as ApproachColorBehaviour
     */
    static PortsList providedPorts();

    NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node;
    std::chrono::steady_clock::time_point last_save;
};

#endif
