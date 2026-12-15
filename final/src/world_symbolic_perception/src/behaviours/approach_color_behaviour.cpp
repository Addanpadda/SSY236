#include "world_symbolic_perception/behaviours/approach_color_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <cmath>

using namespace std::chrono_literals;

ApproachColorBehaviour::ApproachColorBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: StatefulActionNode(name, conf), node(params.nh)
{
    std::string image_topic = "/head_front_camera/rgb/image_raw";
    std::string cmd_vel_topic = "/mobile_base_controller/cmd_vel_unstamped";
    this->getInput("image_topic", image_topic);
    this->getInput("cmd_vel_topic", cmd_vel_topic);

    this->image_sub = this->node->create_subscription<sensor_msgs::msg::Image>(
        image_topic, rclcpp::SensorDataQoS(),
        std::bind(&ApproachColorBehaviour::on_image, this, std::placeholders::_1));
    this->model_states_sub = this->node->create_subscription<gazebo_msgs::msg::ModelStates>(
        "/gazebo/model_states", 1,
        std::bind(&ApproachColorBehaviour::on_model_states, this, std::placeholders::_1));
    this->cmd_vel_pub = this->node->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    this->detection_pub = this->node->create_publisher<sensor_msgs::msg::Image>("/table_detection/image", 1);

    this->wakeup_timer = this->node->create_wall_timer(100ms, [this]() {
        if (this->status() == NodeStatus::RUNNING)
        {
            this->emitWakeUpSignal();
        }
    });
}

PortsList ApproachColorBehaviour::providedPorts()
{
    return { InputPort<std::string>("image_topic", "/head_front_camera/rgb/image_raw", "Camera image topic"),
             InputPort<std::string>("cmd_vel_topic", "/mobile_base_controller/cmd_vel_unstamped", "Velocity command topic"),
             InputPort<double>("hue_min", 350.0, "Lowest hue of the target colour (degrees; wraps around 360 if hue_min > hue_max)"),
             InputPort<double>("hue_max", 12.0, "Highest hue of the target colour (degrees)"),
             InputPort<double>("sat_min", 0.75, "Lowest saturation of the target colour (0-1)"),
             InputPort<double>("sat_max", 1.00, "Highest saturation of the target colour (0-1)"),
             InputPort<double>("val_min", 0.38, "Lowest value (brightness) of the target colour (0-1)"),
             InputPort<double>("val_max", 1.00, "Highest value (brightness) of the target colour (0-1)"),
             InputPort<double>("min_area", 0.0008, "Fraction of the image the colour must cover to count as seen"),
             InputPort<std::string>("target_model", "book_1", "Gazebo model to drive up to"),
             InputPort<std::string>("robot_model", "tiago", "Gazebo model of the robot"),
             InputPort<double>("stop_distance", 1.10, "Stop when the robot is this close to the target model (m, horizontal)"),
             InputPort<double>("search_speed", 0.4, "Rotation speed while searching (rad/s)"),
             InputPort<double>("forward_speed", 0.18, "Forward speed while approaching (m/s)"),
             InputPort<double>("turn_gain", 0.8, "Steering gain: rad/s per unit of horizontal offset"),
             InputPort<double>("timeout_s", 120.0, "Give up (FAILURE) after this many seconds") };
}

void ApproachColorBehaviour::on_image(const sensor_msgs::msg::Image::SharedPtr msg)
{
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        if (!this->running) return;
    }
    const bool bgr = msg->encoding == "bgr8" || msg->encoding == "bgra8";
    int channels;
    if (msg->encoding == "rgb8" || msg->encoding == "bgr8") channels = 3;
    else if (msg->encoding == "rgba8" || msg->encoding == "bgra8") channels = 4;
    else
    {
        RCLCPP_WARN_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 5000,
                             "ApproachColorBehaviour needs rgb8/bgr8/rgba8/bgra8 images, got '%s'", msg->encoding.c_str());
        return;
    }

    const auto blob = color_detector::detect(msg->data.data(), msg->width, msg->height, msg->step,
                                             channels, bgr, this->range, this->min_area);
    bool do_annotate;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        const auto now = std::chrono::steady_clock::now();
        do_annotate = (now - this->last_annotate) > 200ms;
        if (do_annotate) this->last_annotate = now;
    }
    if (do_annotate)
    {
        auto out = std::make_shared<sensor_msgs::msg::Image>(*msg);
        color_detector::annotate(out->data.data(), out->width, out->height, out->step, channels, bgr, this->range);
        this->detection_pub->publish(*out);
    }

    std::lock_guard<std::mutex> lock(this->mutex);
    this->latest_blob = blob;
    this->latest_blob_time = std::chrono::steady_clock::now();
    if (blob.found)
    {
        this->last_found_time = this->latest_blob_time;
        this->last_center_x = blob.center_x;
    }
}

void ApproachColorBehaviour::on_model_states(const gazebo_msgs::msg::ModelStates::SharedPtr msg)
{
    std::string target, robot;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        if (!this->running) return;
        target = this->target_model;
        robot = this->robot_model;
    }
    int target_idx = -1, robot_idx = -1;
    for (size_t i = 0; i < msg->name.size(); ++i)
    {
        if (msg->name[i] == target) target_idx = i;
        if (msg->name[i] == robot) robot_idx = i;
    }
    if (target_idx < 0 || robot_idx < 0) return;
    const auto& t = msg->pose[target_idx].position;
    const auto& r = msg->pose[robot_idx].position;
    std::lock_guard<std::mutex> lock(this->mutex);
    this->distance_to_target = std::hypot(t.x - r.x, t.y - r.y);
    this->distance_time = std::chrono::steady_clock::now();
}

void ApproachColorBehaviour::drive(double linear_x, double angular_z)
{
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = linear_x;
    cmd.angular.z = angular_z;
    this->cmd_vel_pub->publish(cmd);
}

NodeStatus ApproachColorBehaviour::onStart()
{
    this->range = { 350.0, 12.0, 0.75, 1.00, 0.38, 1.00 };
    this->min_area = 0.0008;
    this->stop_distance = 1.10;
    this->target_model = "book_1";
    this->robot_model = "tiago";
    this->search_speed = 0.4;
    this->forward_speed = 0.18;
    this->turn_gain = 0.8;
    this->timeout_s = 120.0;
    this->getInput("hue_min", this->range.hue_min);
    this->getInput("hue_max", this->range.hue_max);
    this->getInput("sat_min", this->range.sat_min);
    this->getInput("sat_max", this->range.sat_max);
    this->getInput("val_min", this->range.val_min);
    this->getInput("val_max", this->range.val_max);
    this->getInput("min_area", this->min_area);
    this->getInput("target_model", this->target_model);
    this->getInput("robot_model", this->robot_model);
    this->getInput("stop_distance", this->stop_distance);
    this->getInput("search_speed", this->search_speed);
    this->getInput("forward_speed", this->forward_speed);
    this->getInput("turn_gain", this->turn_gain);
    this->getInput("timeout_s", this->timeout_s);

    {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->latest_blob = color_detector::Blob();
        this->latest_blob_time = std::chrono::steady_clock::time_point();
        this->last_found_time = std::chrono::steady_clock::time_point();
        this->last_center_x = 0.0;
        this->last_annotate = std::chrono::steady_clock::time_point();
        this->distance_to_target = -1.0;
        this->running = true;
    }
    this->start_time = std::chrono::steady_clock::now();
    RCLCPP_INFO(this->node->get_logger(), "Searching for target '%s' by colour (hue %.0f..%.0f)...",
                this->target_model.c_str(), this->range.hue_min, this->range.hue_max);
    return NodeStatus::RUNNING;
}

NodeStatus ApproachColorBehaviour::onRunning()
{
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - this->start_time).count() > this->timeout_s)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Timed out after %.0f s without reaching '%s'",
                     this->timeout_s, this->target_model.c_str());
        this->onHalted();
        return NodeStatus::FAILURE;
    }

    color_detector::Blob blob;
    bool fresh;
    double distance;
    double since_found_s;
    double last_center_x;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        blob = this->latest_blob;
        fresh = (now - this->latest_blob_time) < 1500ms;
        distance = ((now - this->distance_time) < 2s) ? this->distance_to_target : -1.0;
        since_found_s = std::chrono::duration<double>(now - this->last_found_time).count();
        last_center_x = this->last_center_x;
    }

    if (distance >= 0.0 && distance <= this->stop_distance)
    {
        RCLCPP_INFO(this->node->get_logger(), "Arrived: %.2f m from '%s'", distance, this->target_model.c_str());
        this->onHalted();
        return NodeStatus::SUCCESS;
    }
    if (distance < 0.0 && std::chrono::duration<double>(now - this->start_time).count() > 5.0)
    {
        RCLCPP_ERROR(this->node->get_logger(), "No pose for '%s' or '%s' on /gazebo/model_states",
                     this->target_model.c_str(), this->robot_model.c_str());
        this->onHalted();
        return NodeStatus::FAILURE;
    }

    if (fresh && blob.found)
    {
        const double angular = -this->turn_gain * blob.center_x;
        const double speed = distance >= 0.0
            ? std::min(this->forward_speed, std::max(0.05, 0.4 * (distance - this->stop_distance) + 0.05))
            : this->forward_speed;
        const double linear = std::fabs(blob.center_x) < 0.25 ? speed : 0.0;
        this->drive(linear, angular);
        RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 1000,
                             "Approaching '%s': %.2f m to go (stop at %.2f m), colour %.2f%%, offset %.2f",
                             this->target_model.c_str(), distance, this->stop_distance,
                             blob.area_fraction * 100.0, blob.center_x);
    }
    else if (since_found_s < 1.5)
    {
        this->drive(std::fabs(last_center_x) < 0.25 ? this->forward_speed : 0.0, 0.0);
    }
    else
    {
        this->drive(0.0, this->search_speed);
        RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 2000,
                             "Red book colour not visible, rotating...");
    }
    return NodeStatus::RUNNING;
}

void ApproachColorBehaviour::onHalted()
{
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->running = false;
    }
    this->drive(0.0, 0.0);
}

CreateRosNodePlugin(ApproachColorBehaviour, "ApproachColorBehaviour");
