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

    // Look up the robot's current pose in the map frame; we store it as a proxy for each object's
    // location since the robot cannot drive to the object's actual (occupied) position.
    // We clear the cached transform first so that we can detect a failed lookup.
    this->transform_stamped = geometry_msgs::msg::TransformStamped();
    this->get_current_robot_pose();
    if (this->transform_stamped.header.frame_id.empty())
    {
        RCLCPP_WARN(this->node->get_logger(), "Robot pose unavailable; not storing object poses");
        return NodeStatus::FAILURE;
    }

    const rclcpp::Time stamp = this->node->get_clock()->now();
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    for (const tiago_the_explorer::msg::Object &obj : visible_objects)
    {
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = "map";
        t.child_frame_id = obj.name;
        t.transform.translation.x = this->current_robot_pose.position.x;
        t.transform.translation.y = this->current_robot_pose.position.y;
        t.transform.translation.z = 0.0;
        t.transform.rotation = this->current_robot_pose.orientation;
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