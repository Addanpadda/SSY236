#include "tiago_the_explorer/behaviours/get_object_pose_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

GetObjectPoseBehaviour::GetObjectPoseBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
}

PortsList GetObjectPoseBehaviour::providedPorts()
{
    return { InputPort<std::string>("object_name"),
             InputPort<std::string>("reference_frame", "map", "Frame in which the pose is expressed"),
             OutputPort<geometry_msgs::msg::PoseStamped>("goal_pose") };
}

NodeStatus GetObjectPoseBehaviour::tick()
{
    std::string object_name;
    if (!this->getInput("object_name", object_name) || object_name.empty())
    {
        RCLCPP_ERROR(this->node->get_logger(), "No object_name provided to GetObjectPoseBehaviour.");
        return NodeStatus::FAILURE;
    }

    std::string reference_frame = "map";
    this->getInput("reference_frame", reference_frame);

    geometry_msgs::msg::PoseStamped goal_pose;
    try
    {
        const geometry_msgs::msg::TransformStamped transform =
            this->tf_buffer->lookupTransform(reference_frame, object_name, tf2::TimePointZero);

        goal_pose.header.frame_id = reference_frame;
        goal_pose.pose.position.x = transform.transform.translation.x;
        goal_pose.pose.position.y = transform.transform.translation.y;
        goal_pose.pose.position.z = 0.0;
        goal_pose.pose.orientation = transform.transform.rotation;

        this->cached_poses[object_name] = goal_pose;
    }
    catch (const tf2::TransformException& ex)
    {
        const auto cached_it = this->cached_poses.find(object_name);
        if (cached_it == this->cached_poses.end())
        {
            RCLCPP_WARN(this->node->get_logger(),
                        "Could not look up pose for object %s in frame %s: %s",
                        object_name.c_str(), reference_frame.c_str(), ex.what());
            return NodeStatus::FAILURE;
        }
        RCLCPP_INFO(this->node->get_logger(),
                    "Using cached pose for object %s.", object_name.c_str());
        goal_pose = cached_it->second;
    }

    goal_pose.header.stamp = this->node->get_clock()->now();
    RCLCPP_INFO(this->node->get_logger(),
                "Goal pose for %s in %s: (%.2f, %.2f)",
                object_name.c_str(), reference_frame.c_str(),
                goal_pose.pose.position.x, goal_pose.pose.position.y);

    this->setOutput("goal_pose", goal_pose);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(GetObjectPoseBehaviour, "GetObjectPoseBehaviour");

