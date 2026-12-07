#include "tiago_the_explorer/behaviours/select_next_object_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

using namespace std::chrono_literals;

SelectNextObjectBehaviour::SelectNextObjectBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf),
  node(params.nh),
  kb_srv_name("/kb/get_fluent_assertions"),
  seed_parsed(false),
  next_object_index(0)
{
    this->getInput("kb_fluent_assertion_srv_name", this->kb_srv_name);
    this->kb_client = this->node->create_client<robot_swiss_knife_msgs::srv::GetFluentAssertions>(this->kb_srv_name);

    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock(), tf2::durationFromSec(30.0));
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
}

PortsList SelectNextObjectBehaviour::providedPorts()
{
    return { InputPort<std::string>("objects_to_patrol", "", "Optional semicolon-separated seed list of patrol objects"),
             InputPort<std::string>("kb_fluent_assertion_srv_name", "/kb/get_fluent_assertions", "KB retrieval service name"),
             OutputPort<std::string>("target_object") };
}

void SelectNextObjectBehaviour::add_unique_object(const std::string& obj_name)
{
    if (obj_name.empty() || obj_name == "true" || obj_name == "false" ||
        obj_name == "ground_plane" || obj_name == "tiago" ||
        obj_name == "map" || obj_name == "odom" ||
        obj_name == "base_link" || obj_name == "base_footprint")
    {
        return;
    }

    if (std::find(this->objects_to_patrol.begin(), this->objects_to_patrol.end(), obj_name) ==
        this->objects_to_patrol.end())
    {
        this->objects_to_patrol.push_back(obj_name);
        RCLCPP_INFO(this->node->get_logger(),
                    "Added discovered object '%s' to patrol list (%zu total).",
                    obj_name.c_str(), this->objects_to_patrol.size());
    }
}

void SelectNextObjectBehaviour::extract_objects_from_str(const std::string& objects_str)
{
    std::stringstream ss(objects_str);
    std::string object;
    while (std::getline(ss, object, ';'))
    {
        this->add_unique_object(object);
    }
}

void SelectNextObjectBehaviour::refresh_discovered_objects()
{
    // 1. Add all objects currently stored as facts in the knowledge base
    if (this->kb_client && this->kb_client->service_is_ready())
    {
        auto request = std::make_shared<robot_swiss_knife_msgs::srv::GetFluentAssertions::Request>();
        request->name = "";
        auto future = this->kb_client->async_send_request(request);
        if (future.wait_for(1s) == std::future_status::ready)
        {
            const auto response = future.get();
            for (const auto& fluent : response->fluents)
            {
                for (const auto& param : fluent.params)
                {
                    this->add_unique_object(param.value);
                }
                this->add_unique_object(fluent.value);
            }
        }
    }

    // 2. Also add any object frame published directly under "map" in TF
    if (this->tf_buffer->_frameExists("map"))
    {
        std::vector<std::string> all_frames;
        this->tf_buffer->_getFrameStrings(all_frames);
        for (const auto& frame : all_frames)
        {
            std::string parent;
            if (this->tf_buffer->_getParent(frame, tf2::TimePointZero, parent) && parent == "map")
            {
                this->add_unique_object(frame);
            }
        }
    }
}

NodeStatus SelectNextObjectBehaviour::tick()
{
    if (!this->seed_parsed)
    {
        std::string objects_str;
        if (this->getInput("objects_to_patrol", objects_str))
        {
            this->extract_objects_from_str(objects_str);
        }
        this->seed_parsed = true;
    }

    this->refresh_discovered_objects();

    if (this->objects_to_patrol.empty())
    {
        RCLCPP_ERROR(this->node->get_logger(), "No objects to patrol are available.");
        return NodeStatus::FAILURE;
    }

    // Look up the robot's current pose so we prefer advancing to an object at a different location
    // rather than lingering twice in a row on two colocated objects (e.g. bowl & cafe_table).
    bool have_robot_pose = false;
    double robot_x = 0.0;
    double robot_y = 0.0;
    try
    {
        const auto robot_tf = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
        robot_x = robot_tf.transform.translation.x;
        robot_y = robot_tf.transform.translation.y;
        have_robot_pose = true;
    }
    catch (const tf2::TransformException&)
    {
    }

    const size_t n = this->objects_to_patrol.size();
    size_t chosen_idx = this->next_object_index % n;
    bool found_distant = false;

    for (size_t offset = 0; offset < n; ++offset)
    {
        const size_t idx = (this->next_object_index + offset) % n;
        const std::string& candidate = this->objects_to_patrol[idx];

        std::string errstr;
        if (!this->tf_buffer->_frameExists(candidate) ||
            !this->tf_buffer->canTransform("map", candidate, tf2::TimePointZero, &errstr))
        {
            continue;
        }

        if (!have_robot_pose)
        {
            chosen_idx = idx;
            found_distant = true;
            break;
        }

        try
        {
            const auto obj_tf = this->tf_buffer->lookupTransform("map", candidate, tf2::TimePointZero);
            const double dist = std::hypot(
                obj_tf.transform.translation.x - robot_x,
                obj_tf.transform.translation.y - robot_y);
            if (dist >= 0.45)
            {
                chosen_idx = idx;
                found_distant = true;
                break;
            }
        }
        catch (const tf2::TransformException&)
        {
        }
    }

    // Fallback: if all known objects are currently nearby or TF isn't populated yet, advance sequentially
    if (!found_distant)
    {
        chosen_idx = this->next_object_index % n;
    }

    const std::string target_object = this->objects_to_patrol[chosen_idx];
    this->next_object_index = (chosen_idx + 1) % n;

    RCLCPP_INFO(this->node->get_logger(),
                "Selected next patrol target: %s (%zu/%zu known objects)",
                target_object.c_str(), chosen_idx + 1, n);
    this->setOutput("target_object", target_object);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(SelectNextObjectBehaviour, "SelectNextObjectBehaviour");
