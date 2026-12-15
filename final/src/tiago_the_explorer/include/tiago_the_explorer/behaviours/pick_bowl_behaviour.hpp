#ifndef PICK_BOWL_BEHAVIOUR_HPP
#define PICK_BOWL_BEHAVIOUR_HPP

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

/**
 * Picks up a plate or bowl from a table by catching its near rim from the side with a simple, fixed sequence
 * (the first arm move is tried with a few different gripper orientations, see tick(), and the one that works
 * is used for the rest):
 *   open gripper -> hand in front of the rim at table height, fingers closing vertically -> straight in over
 *   the rim -> close gripper -> lift.
 * The object position is taken from the Gazebo ground truth (/gazebo/model_states) and converted
 * into the robot's own frame, the arm is moved with MoveIt (the move_group /move_action action)
 * and the gripper with its joint trajectory controller. While it runs the base is
 * held at its starting pose with a feedback controller (the base drifts when only zero velocity is
 * commanded), and the poses are re-read before every arm move so that a drifting base does not matter.
 * Returns SUCCESS if every step worked, otherwise FAILURE.
 */
class PickBowlBehaviour : public StatefulActionNode
{
public:
    PickBowlBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);
    ~PickBowlBehaviour() override;

    /**
     * Input ports (defaults in the .cpp): object_name, robot_name,
     * table_name, table_size (Gazebo model name and edge length (m) of the table top, which is added to
     * MoveIt's planning scene as a box so that the arm does not plan through it; empty name = no table), arm_group, ee_link, base_frame,
     * rim_offset (m, distance from the object's centre to the near rim that is grasped),
     * grasp_height (m, height of the gripper's centre above the object's model origin; the lowest height
     * tried, MoveIt may force it a little higher), approach_distance (m, how far in front of the rim the
     * straight move in starts), insert_depth (m, how far past the rim's outer edge the gripper moves before
     * closing), lift_height (m),
     * grasp_roll, grasp_pitch, grasp_yaw (preferred end effector orientation in the base frame),
     * orientation_tolerance (rad),
     * gripper_open, gripper_closed (finger joint positions)
     */
    static PortsList providedPorts();

    // The pick runs in a background thread so that the tree keeps ticking (the camera images keep
    // being saved) while the arm moves.
    NodeStatus onStart() override;
    NodeStatus onRunning() override;
    void onHalted() override;

private:
    NodeStatus run_pick();  // the whole pick, blocking; runs in the background thread
    bool get_object_in_base_frame(const std::string& object, const std::string& robot, geometry_msgs::msg::Point& out,
                                  double* relative_yaw = nullptr);
    bool move_arm(const std::string& group, const std::string& ee_link, const std::string& frame,
                  const geometry_msgs::msg::Point& target, double roll, double pitch, double yaw, double tolerance,
                  double planning_time = 5.0);
    /** Straight-line move of the end effector to `target` (MoveIt Cartesian path). The hand keeps the orientation it
     *  has now (the given roll/pitch/yaw are only used if its pose cannot be read from tf). */
    bool move_line(const std::string& group, const std::string& ee_link, const std::string& frame,
                   const geometry_msgs::msg::Point& target, double roll, double pitch, double yaw);
    bool move_gripper(double position);

    /** Re-reads the object (and table) poses from Gazebo in the robot's current base frame. */
    bool refresh_targets(const std::string& object, const std::string& robot, const std::string& table_name,
                         geometry_msgs::msg::Point& object_pos);
    /** Height of a model above the Gazebo world origin (ground truth). */
    bool get_model_world_z(const std::string& model, double& z);
    /** Waits until the robot has stopped moving (Gazebo ground truth). */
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
    std::atomic<bool> holding{false};  // while true, the base is driven back to hold_x/hold_y/hold_yaw
    std::string hold_robot;            // protected by mutex, like the hold goal below
    double hold_x = 0.0, hold_y = 0.0, hold_yaw = 0.0;

    std::optional<geometry_msgs::msg::Pose> table_pose;  // table top box in the base frame, set in tick()
    double table_size = 0.92;
    std::optional<geometry_msgs::msg::Point> avoid_bowl;  // if set, the bowl is added as an obstacle at this point (base frame)
    int last_move_error = 0;  // MoveIt error code of the last move_arm() (1 = success)

    std::mutex mutex;
    gazebo_msgs::msg::ModelStates::SharedPtr latest_states;
};

#endif
