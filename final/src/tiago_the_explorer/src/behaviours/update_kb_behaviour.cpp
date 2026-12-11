#include "tiago_the_explorer/behaviours/update_kb_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

UpdateKBBehaviour::UpdateKBBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->getInput("kb_update_srv_name", this->kb_update_srv_name);

    RCLCPP_INFO(this->node->get_logger(), "Creating a KB update client for server %s", this->kb_update_srv_name.c_str());
    this->kb_update_client = node->create_client<robot_swiss_knife_msgs::srv::UpdateKB>(this->kb_update_srv_name);
    while (!this->kb_update_client->wait_for_service(1s))
    {
        RCLCPP_INFO(this->node->get_logger(), "Service %s not available, waiting...", this->kb_update_srv_name.c_str());
    }
    RCLCPP_INFO(this->node->get_logger(), "Client for service %s created", this->kb_update_srv_name.c_str());
}

PortsList UpdateKBBehaviour::providedPorts()
{
    return { InputPort<std::string>("kb_update_srv_name"),
             InputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("scene_symbols") };
}

NodeStatus UpdateKBBehaviour::tick()
{
    std::vector<robot_swiss_knife_msgs::msg::Fluent> scene_symbols;
    this->getInput("scene_symbols", scene_symbols);

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Copy the implementation of this behaviour from Assignment 3
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here
    auto request = std::make_shared<robot_swiss_knife_msgs::srv::UpdateKB::Request>();
    request->operation = robot_swiss_knife_msgs::srv::UpdateKB::Request::INSERT;
    request->fluents = scene_symbols;	

	auto future = this->kb_update_client->async_send_request(request);
    if (future.wait_for(2s) != std::future_status::ready)
    {
        RCLCPP_ERROR(this->node->get_logger(),
                     "Timed out waiting for %s response.", this->kb_update_srv_name.c_str());
        return NodeStatus::FAILURE;
    }
	
	auto response = future.get();
    if (!response->success)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Knowledge base update failed.");
        return NodeStatus::FAILURE;
    }
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(UpdateKBBehaviour, "UpdateKBBehaviour");