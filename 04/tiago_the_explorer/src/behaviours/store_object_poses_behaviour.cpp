#include "tiago_the_explorer/behaviours/store_object_poses_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

StoreObjectPosesBehaviour::StoreObjectPosesBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
    this->tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this->node);
}

PortsList StoreObjectPosesBehaviour::providedPorts()
{
    return { InputPort<std::vector<tiago_the_explorer::msg::Object>>("visible_objects") };
}

NodeStatus StoreObjectPosesBehaviour::tick()
{
    std::vector<tiago_the_explorer::msg::Object> visible_objects;
    this->getInput("visible_objects", visible_objects);

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Publish the object locations as transforms in the TF tree (with respect to the map frame).
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here

    // Look up the robot's current pose in the map frame; retry briefly in case SLAM's map->odom
    // transform had a momentary extrapolation/latency gap so newly found objects are never dropped.
    this->transform_stamped = geometry_msgs::msg::TransformStamped();
    for (int attempt = 0; attempt < 5; ++attempt)
    {
        this->get_current_robot_pose();
        if (!this->transform_stamped.header.frame_id.empty())
        {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    if (this->transform_stamped.header.frame_id.empty())
    {
        RCLCPP_WARN(this->node->get_logger(), "Robot pose unavailable in map frame; skipping TF broadcast this tick");
        return NodeStatus::FAILURE;
    }

    // Use the TF transform's simulation timestamp rather than wall-clock time so TF stays consistent
    const rclcpp::Time stamp = this->transform_stamped.header.stamp;
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    for (const tiago_the_explorer::msg::Object &obj : visible_objects)
    {
        if (obj.name == "ground_plane" || obj.name == "tiago")
        {
            continue;
        }
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = "map";
        t.child_frame_id = obj.name;
        t.transform.translation.x = this->current_robot_pose.position.x;
        t.transform.translation.y = this->current_robot_pose.position.y;
        t.transform.translation.z = 0.0;

        // Orient the stored proxy pose toward the observed object rather than an arbitrary driving heading
        const double yaw = std::atan2(
            obj.pose.position.y - this->current_robot_pose.position.y,
            obj.pose.position.x - this->current_robot_pose.position.x);
        t.transform.rotation.x = 0.0;
        t.transform.rotation.y = 0.0;
        t.transform.rotation.z = std::sin(yaw * 0.5);
        t.transform.rotation.w = std::cos(yaw * 0.5);
        transforms.push_back(t);

        RCLCPP_INFO(this->node->get_logger(), "Storing pose (%.2f, %.2f) for object %s",
                    t.transform.translation.x, t.transform.translation.y, obj.name.c_str());
    }

    if (!transforms.empty())
    {
        this->tf_broadcaster->sendTransform(transforms);
    }

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    return NodeStatus::SUCCESS;
}

void StoreObjectPosesBehaviour::get_current_robot_pose()
{
    try
    {
        this->transform_stamped = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
        this->current_robot_pose.position.x = this->transform_stamped.transform.translation.x;
        this->current_robot_pose.position.y = this->transform_stamped.transform.translation.y;
        this->current_robot_pose.orientation = this->transform_stamped.transform.rotation;
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_INFO( this->node->get_logger(), "Could not transform base_link to map: %s", ex.what());
        return;
    }
}

CreateRosNodePlugin(StoreObjectPosesBehaviour, "StoreObjectPosesBehaviour");