#ifndef PICK_BOOK_BEHAVIOUR_HPP
#define PICK_BOOK_BEHAVIOUR_HPP

#include <atomic>
#include <future>
#include <mutex>
#include <optional>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <gazebo_msgs/msg/model_states.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/srv/get_cartesian_path.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace BT;

class PickBookBehaviour : public StatefulActionNode
{
public:
    PickBookBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);
    ~PickBookBehaviour() override;

    static PortsList providedPorts();

    NodeStatus onStart() override;
    NodeStatus onRunning() override;
    void onHalted() override;

private:
    NodeStatus run_pick();
    bool get_object_in_base_frame(const std::string& object, const std::string& robot, geometry_msgs::msg::Point& out,
                                  double* relative_yaw = nullptr);
    bool move_arm(const std::string& group, const std::string& ee_link, const std::string& frame,
                  const geometry_msgs::msg::Point& target, double roll, double pitch, double yaw, double tolerance,
                  double planning_time = 5.0);
    bool move_line(const std::string& group, const std::string& ee_link, const std::string& frame,
                   const geometry_msgs::msg::Point& target, double roll, double pitch, double yaw,
                   bool keep_current_orientation = true);
    bool move_gripper(double position);

    bool refresh_targets(const std::string& object, const std::string& robot, const std::string& shelf_name,
                         geometry_msgs::msg::Point& object_pos);
    bool get_model_world_point(const std::string& model, geometry_msgs::msg::Point& pt);
    bool wait_until_still(const std::string& robot, double timeout_s);

    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr model_states_sub;
    rclcpp_action::Client<moveit_msgs::action::MoveGroup>::SharedPtr move_client;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    rclcpp::Client<moveit_msgs::srv::GetCartesianPath>::SharedPtr cartesian_client;
    rclcpp_action::Client<moveit_msgs::action::ExecuteTrajectory>::SharedPtr execute_client;
    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr gripper_client;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;
    rclcpp::TimerBase::SharedPtr hold_timer;
    rclcpp::TimerBase::SharedPtr wakeup_timer;
    std::future<NodeStatus> pick_future;
    std::atomic<bool> halt_requested{false};
    std::atomic<bool> holding{false};
    std::string hold_robot;
    double hold_x = 0.0, hold_y = 0.0, hold_yaw = 0.0;

    std::optional<geometry_msgs::msg::Pose> shelf_pose;
    double shelf_width = 0.90;
    double shelf_depth = 0.40;
    double shelf_height = 1.20;
    int last_move_error = 0;

    std::mutex mutex;
    gazebo_msgs::msg::ModelStates::SharedPtr latest_states;
};

#endif
