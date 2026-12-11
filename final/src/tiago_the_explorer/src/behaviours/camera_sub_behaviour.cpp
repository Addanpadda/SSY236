#include "tiago_the_explorer/behaviours/camera_sub_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

CameraSubBehaviour::CameraSubBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosTopicSubNode<sensor_msgs::msg::Image>(name, conf, params)
{}

PortsList CameraSubBehaviour::providedPorts()
{
    return providedBasicPorts({
        OutputPort<sensor_msgs::msg::Image>("image")
    });
}

NodeStatus CameraSubBehaviour::onTick(const std::shared_ptr<sensor_msgs::msg::Image>& msg)
{
    if(msg)
    {
        this->setOutput("image", *msg);
        return NodeStatus::SUCCESS;
    }
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(CameraSubBehaviour, "CameraSubBehaviour");
