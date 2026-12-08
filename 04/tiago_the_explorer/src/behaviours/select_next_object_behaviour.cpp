#include "tiago_the_explorer/behaviours/select_next_object_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

using namespace std::chrono_literals;

/**
 * Sets up the ROS 2 KB client, TF2 listener, and background timer so discovered
 * object frames and their proxy positions remain available throughout patrolling.
 */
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

    this->cache_timer = this->node->create_wall_timer(
        250ms, std::bind(&SelectNextObjectBehaviour::cache_object_transforms, this));
}

/**
 * Defines the input ports for seed objects / KB service name and the output port
 * that writes the chosen target_object to the blackboard.
 */
PortsList SelectNextObjectBehaviour::providedPorts()
{
    return { InputPort<std::string>("objects_to_patrol", "", "Semicolon-separated seed list of patrol objects"),
             InputPort<std::string>("kb_fluent_assertion_srv_name", "/kb/get_fluent_assertions", "KB retrieval service name"),
             OutputPort<std::string>("target_object") };
}

/**
 * Filters out non-object frame/literal names and inserts obj_name into
 * objects_to_patrol if it has not been added yet.
 */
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

/**
 * Splits a semicolon-delimited string of object names and registers each one
 * in objects_to_patrol.
 */
void SelectNextObjectBehaviour::extract_objects_from_str(const std::string& objects_str)
{
    std::stringstream ss(objects_str);
    std::string object;
    while (std::getline(ss, object, ';'))
    {
        this->add_unique_object(object);
    }
}

/**
 * Scans active TF frames parented by "map" and caches each discovered object's
 * XY proxy pose before the 30-second TF buffer window expires during patrolling.
 */
void SelectNextObjectBehaviour::cache_object_transforms()
{
    if (!this->tf_buffer->_frameExists("map"))
    {
        return;
    }

    std::vector<std::string> all_frames;
    this->tf_buffer->_getFrameStrings(all_frames);
    for (const auto& frame : all_frames)
    {
        if (frame.empty() || frame == "map" || frame == "odom" ||
            frame == "base_link" || frame == "base_footprint" ||
            frame == "ground_plane" || frame == "tiago")
        {
            continue;
        }

        std::string parent;
        if (!this->tf_buffer->_getParent(frame, tf2::TimePointZero, parent) || parent != "map")
        {
            continue;
        }

        std::string errstr;
        if (!this->tf_buffer->canTransform("map", frame, tf2::TimePointZero, &errstr))
        {
            continue;
        }

        try
        {
            const auto t = this->tf_buffer->lookupTransform("map", frame, tf2::TimePointZero);
            std::lock_guard<std::mutex> lock(this->mutex);
            this->cached_xy[frame] = { t.transform.translation.x, t.transform.translation.y };
        }
        catch (const tf2::TransformException&)
        {
        }
    }
}

/**
 * Adds any discovered objects that have a stored or cached "map -> <object>" TF
 * pose (and/or KB entry backed by a cached pose) so all visited objects become
 * patrol targets.
 */
void SelectNextObjectBehaviour::refresh_discovered_objects()
{
    this->cache_object_transforms();

    std::vector<std::string> cached_names;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        cached_names.reserve(this->cached_xy.size());
        for (const auto& kv : this->cached_xy)
        {
            cached_names.push_back(kv.first);
        }
    }

    for (const auto& name : cached_names)
    {
        this->add_unique_object(name);
    }

    if (this->kb_client && this->kb_client->service_is_ready())
    {
        auto request = std::make_shared<robot_swiss_knife_msgs::srv::GetFluentAssertions::Request>();
        request->name = "";
        auto future = this->kb_client->async_send_request(request);
        if (future.wait_for(1s) == std::future_status::ready)
        {
            const auto response = future.get();
            std::lock_guard<std::mutex> lock(this->mutex);
            for (const auto& fluent : response->fluents)
            {
                for (const auto& param : fluent.params)
                {
                    if (this->cached_xy.find(param.value) != this->cached_xy.end())
                    {
                        this->add_unique_object(param.value);
                    }
                }
                if (this->cached_xy.find(fluent.value) != this->cached_xy.end())
                {
                    this->add_unique_object(fluent.value);
                }
            }
        }
    }
}

/**
 * Selects the next patrol target in round-robin order, skipping colocated objects
 * right next to the robot or the previous station (< 0.85 m) when a more distant
 * station is available so TIAGo continuously moves across the room.
 */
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

    std::unordered_map<std::string, std::pair<double, double>> poses_snapshot;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        poses_snapshot = this->cached_xy;
    }

    bool have_last_xy = false;
    double last_x = 0.0;
    double last_y = 0.0;
    if (!this->last_target_object.empty())
    {
        const auto it = poses_snapshot.find(this->last_target_object);
        if (it != poses_snapshot.end())
        {
            last_x = it->second.first;
            last_y = it->second.second;
            have_last_xy = true;
        }
    }

    const size_t n = this->objects_to_patrol.size();
    size_t chosen_idx = this->next_object_index % n;
    bool found_distant = false;

    for (size_t offset = 0; offset < n; ++offset)
    {
        const size_t idx = (this->next_object_index + offset) % n;
        const std::string& candidate = this->objects_to_patrol[idx];
        const auto pos_it = poses_snapshot.find(candidate);
        if (pos_it == poses_snapshot.end())
        {
            continue;
        }

        const double cx = pos_it->second.first;
        const double cy = pos_it->second.second;
        const bool far_from_robot = !have_robot_pose || (std::hypot(cx - robot_x, cy - robot_y) >= 0.85);
        const bool far_from_last = !have_last_xy || (std::hypot(cx - last_x, cy - last_y) >= 0.65);
        if (far_from_robot && far_from_last)
        {
            chosen_idx = idx;
            found_distant = true;
            break;
        }
    }

    if (!found_distant)
    {
        for (size_t offset = 0; offset < n; ++offset)
        {
            const size_t idx = (this->next_object_index + offset) % n;
            const std::string& candidate = this->objects_to_patrol[idx];
            if (candidate != this->last_target_object && poses_snapshot.find(candidate) != poses_snapshot.end())
            {
                chosen_idx = idx;
                found_distant = true;
                break;
            }
        }
    }

    const std::string target_object = this->objects_to_patrol[chosen_idx];
    this->last_target_object = target_object;
    this->next_object_index = (chosen_idx + 1) % n;

    RCLCPP_INFO(this->node->get_logger(),
                "Selected next patrol target: %s (%zu/%zu known objects)",
                target_object.c_str(), chosen_idx + 1, n);
    this->setOutput("target_object", target_object);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(SelectNextObjectBehaviour, "SelectNextObjectBehaviour");
