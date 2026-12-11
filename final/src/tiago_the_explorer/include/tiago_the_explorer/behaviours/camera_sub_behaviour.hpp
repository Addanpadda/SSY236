#ifndef CAMERA_SUB_BEHAVIOUR_HPP
#define CAMERA_SUB_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_topic_sub_node.hpp>
#include <sensor_msgs/msg/image.hpp>

using namespace BT;

/**
 * A behaviour that subscribes to a camera image topic of the robot (e.g.
 * /head_front_camera/rgb/image_raw) and stores the latest image on the blackboard.
 */
class CameraSubBehaviour : public RosTopicSubNode<sensor_msgs::msg::Image>
{
public:
    CameraSubBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * topic_name (std::string): image topic to subscribe to
     * - Output ports:
     *     * image (sensor_msgs::msg::Image): the latest received image
     */
    static PortsList providedPorts();

    /**
     * Returns SUCCESS upon receiving a new image, FAILURE if none has arrived yet.
     */
    virtual NodeStatus onTick(const std::shared_ptr<sensor_msgs::msg::Image>& msg) override;
};

#endif
