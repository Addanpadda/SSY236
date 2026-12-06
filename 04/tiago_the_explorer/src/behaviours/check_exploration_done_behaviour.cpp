#include "tiago_the_explorer/behaviours/check_exploration_done_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

CheckExplorationDoneBehaviour::CheckExplorationDoneBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->getInput("kb_fluent_assertion_srv_name", this->kb_fluent_assertion_srv_name);

    RCLCPP_INFO(this->node->get_logger(), "Creating a KB fluent assertion retrieval client for server %s", this->kb_fluent_assertion_srv_name.c_str());
    this->kb_fluent_assertion_client = node->create_client<robot_swiss_knife_msgs::srv::GetFluentAssertions>(this->kb_fluent_assertion_srv_name);
    while (!this->kb_fluent_assertion_client->wait_for_service(1s))
    {
        RCLCPP_INFO(this->node->get_logger(), "Service %s not available, waiting...", this->kb_fluent_assertion_srv_name.c_str());
    }
    RCLCPP_INFO(this->node->get_logger(), "Client for service %s created", this->kb_fluent_assertion_srv_name.c_str());

    std::string objects_str;
    this->getInput("objects_to_find", objects_str);
    this->extract_objects_from_str(objects_str);
}

PortsList CheckExplorationDoneBehaviour::providedPorts()
{
    return { InputPort<std::string>("kb_fluent_assertion_srv_name"),
             InputPort<std::string>("objects_to_find") };
}

void CheckExplorationDoneBehaviour::extract_objects_from_str(const std::string &objects_str)
{
    if (this->objects_to_find.size() != 0) return;

    unsigned int current_index = 0;
    for(unsigned int i=0; i<objects_str.size(); i++)
    {
        if (objects_str[i] == ';')
        {
            std::string object = objects_str.substr(current_index, i-current_index);
            this->objects_to_find.push_back(object);
            current_index = i + 1;
        }
        else if (i == objects_str.size()-1)
        {
            std::string object = objects_str.substr(current_index);
            this->objects_to_find.push_back(object);
        }
    }
}

NodeStatus CheckExplorationDoneBehaviour::tick()
{
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Implement the behaviour that checks whether an object has been found.
    //       Feel free to use the above object_found method in your implementation.
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here

    // Ask the KB for all fluent assertions (an empty name means "return everything")
    auto request = std::make_shared<robot_swiss_knife_msgs::srv::GetFluentAssertions::Request>();
    request->name = "";

    auto future = this->kb_fluent_assertion_client->async_send_request(request);
    if (future.wait_for(2s) != std::future_status::ready)
    {
        RCLCPP_ERROR(this->node->get_logger(),
                     "Timed out waiting for %s response.", this->kb_fluent_assertion_srv_name.c_str());
        return NodeStatus::FAILURE;
    }
    auto response = future.get();

    // The exploration is done only if every object we are looking for appears in the KB,
    // either as the fluent value (e.g. "on" -> value) or as one of the fluent parameters.
    for (const std::string &object : this->objects_to_find)
    {
        bool found = false;
        for (const auto &fluent : response->fluents)
        {
            if (fluent.value == object)
            {
                found = true;
                break;
            }
            for (const auto &param : fluent.params)
            {
                if (param.value == object)
                {
                    found = true;
                    break;
                }
            }
            if (found) break;
        }

        if (!found)
        {
            return NodeStatus::FAILURE;
        }
    }

    RCLCPP_INFO(this->node->get_logger(), "All target objects have been found");
    return NodeStatus::SUCCESS;

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
}

CreateRosNodePlugin(CheckExplorationDoneBehaviour, "CheckExplorationDoneBehaviour");