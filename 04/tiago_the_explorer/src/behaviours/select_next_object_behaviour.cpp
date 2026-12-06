#include "tiago_the_explorer/behaviours/select_next_object_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <sstream>

SelectNextObjectBehaviour::SelectNextObjectBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh), next_object_index(0)
{}

PortsList SelectNextObjectBehaviour::providedPorts()
{
    return { InputPort<std::string>("objects_to_patrol"),
             OutputPort<std::string>("target_object") };
}

void SelectNextObjectBehaviour::extract_objects_from_str(const std::string& objects_str)
{
    std::stringstream ss(objects_str);
    std::string object;
    while (std::getline(ss, object, ';'))
    {
        if (!object.empty())
        {
            this->objects_to_patrol.push_back(object);
        }
    }
}

NodeStatus SelectNextObjectBehaviour::tick()
{
    if (this->objects_to_patrol.empty())
    {
        std::string objects_str;
        if (this->getInput("objects_to_patrol", objects_str))
        {
            this->extract_objects_from_str(objects_str);
        }
    }

    if (this->objects_to_patrol.empty())
    {
        RCLCPP_ERROR(this->node->get_logger(), "No objects to patrol were specified.");
        return NodeStatus::FAILURE;
    }

    const std::string target_object = this->objects_to_patrol[this->next_object_index];
    this->next_object_index = (this->next_object_index + 1) % this->objects_to_patrol.size();

    RCLCPP_INFO(this->node->get_logger(), "Selected next patrol target: %s", target_object.c_str());
    this->setOutput("target_object", target_object);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(SelectNextObjectBehaviour, "SelectNextObjectBehaviour");

