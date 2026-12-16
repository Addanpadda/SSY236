#include "world_symbolic_perception/behaviours/approach_color_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <cmath>

using namespace std::chrono_literals;

ApproachColorBehaviour::ApproachColorBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: StatefulActionNode(name, conf), node(params.nh)
{
    std::string image_topic = "/head_front_camera/rgb/image_raw";
    std::string cmd_vel_topic = "/mobile_base_controller/cmd_vel_unstamped";
    std::string learning_topic = "/table_learning/detection";
    this->getInput("image_topic", image_topic);
    this->getInput("cmd_vel_topic", cmd_vel_topic);
    this->getInput("learning_topic", learning_topic);

    // Sensor-data QoS (best effort) can receive from both best-effort and reliable publishers
    this->image_sub = this->node->create_subscription<sensor_msgs::msg::Image>(
        image_topic, rclcpp::SensorDataQoS(),
        std::bind(&ApproachColorBehaviour::on_image, this, std::placeholders::_1));
    this->model_states_sub = this->node->create_subscription<gazebo_msgs::msg::ModelStates>(
        "/gazebo/model_states", 1,
        std::bind(&ApproachColorBehaviour::on_model_states, this, std::placeholders::_1));
    this->learning_sub = this->node->create_subscription<world_symbolic_perception::msg::TableDetection>(
        learning_topic, 10,
        std::bind(&ApproachColorBehaviour::on_learned_detection, this, std::placeholders::_1));
    this->cmd_vel_pub = this->node->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    this->detection_pub = this->node->create_publisher<sensor_msgs::msg::Image>("/table_detection/image", 1);

    // The tree only ticks slowly; wake it 10 times per second while we are running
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
             InputPort<bool>("use_learning_node", true,
                             "Steer with the table learning node's detections (scripts/table_learning_node.py) while it "
                             "is running (before its first model: keep searching); otherwise, or when false, use the "
                             "hand-tuned hue/sat/val range below"),
             InputPort<std::string>("learning_topic", "/table_learning/detection", "TableDetection topic of the learning node"),
             // Fallback when the learning node is not running. Light wood table top, measured from a camera
             // image: hue ~41 deg, saturation ~0.5, value ~0.57
             InputPort<double>("hue_min", 35.0, "Lowest hue of the target colour (degrees)"),
             InputPort<double>("hue_max", 48.0, "Highest hue of the target colour (degrees)"),
             InputPort<double>("sat_min", 0.40, "Lowest saturation of the target colour (0-1)"),
             InputPort<double>("sat_max", 0.68, "Highest saturation of the target colour (0-1)"),
             InputPort<double>("val_min", 0.45, "Lowest value (brightness) of the target colour (0-1)"),
             InputPort<double>("val_max", 0.72, "Highest value (brightness) of the target colour (0-1)"),
             InputPort<double>("min_area", 0.005, "Fraction of the image the colour must cover to count as seen"),
             InputPort<std::string>("target_model", "bowl", "Gazebo model to drive up to"),
             InputPort<std::string>("robot_model", "tiago", "Gazebo model of the robot"),
             InputPort<double>("stop_distance", 1.00, "Stop when the robot is this close to the target model (m, horizontal)"),
             InputPort<double>("search_speed", 0.4, "Rotation speed while searching (rad/s)"),
             InputPort<double>("forward_speed", 0.15, "Forward speed while approaching (m/s)"),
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

    color_detector::RangeClassifier is_table;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        is_table.range = this->range;
    }

    const auto blob = color_detector::detect(msg->data.data(), msg->width, msg->height, msg->step,
                                             channels, bgr, is_table, this->min_area);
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
        color_detector::annotate(out->data.data(), out->width, out->height, out->step, channels, bgr, is_table);
        this->detection_pub->publish(*out);
    }

    std::lock_guard<std::mutex> lock(this->mutex);
    this->latest_blob = blob;
    this->latest_blob_time = std::chrono::steady_clock::now();
}

void ApproachColorBehaviour::on_learned_detection(const world_symbolic_perception::msg::TableDetection::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(this->mutex);
    this->node_ready = msg->model_ready;
    this->node_blob.found = msg->model_ready && msg->table_visible;  // no model yet: "not seen" -> keep searching
    this->node_blob.area_fraction = msg->area_fraction;
    this->node_blob.center_x = msg->center_x;
    this->node_msg_time = std::chrono::steady_clock::now();
    this->node_model_version = msg->model_version;
    this->node_labelled_frames = msg->labelled_frames;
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
    this->range = { 35.0, 48.0, 0.40, 0.68, 0.45, 0.72 };
    this->min_area = 0.005; this->stop_distance = 1.00;
    this->target_model = "bowl"; this->robot_model = "tiago";
    this->search_speed = 0.4; this->forward_speed = 0.15; this->turn_gain = 0.8; this->timeout_s = 120.0;
    this->getInput("hue_min", this->range.hue_min);
    this->getInput("hue_max", this->range.hue_max);
    this->getInput("sat_min", this->range.sat_min);
    this->getInput("sat_max", this->range.sat_max);
    this->getInput("val_min", this->range.val_min);
    this->getInput("val_max", this->range.val_max);
    this->use_learning_node = true;
    this->getInput("use_learning_node", this->use_learning_node);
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
        this->node_blob = color_detector::Blob();
        this->node_msg_time = std::chrono::steady_clock::time_point();
        this->node_ready = false;
        this->active_source.clear();
        this->last_found_time = std::chrono::steady_clock::time_point();
        this->last_center_x = 0.0;
        this->last_annotate = std::chrono::steady_clock::time_point();
        this->distance_to_target = -1.0;
        this->running = true;
    }
    this->start_time = std::chrono::steady_clock::now();
    if (this->use_learning_node)
        RCLCPP_INFO(this->node->get_logger(), "Searching for the table (learning node, fallback: hand-tuned colour range)...");
    else
        RCLCPP_INFO(this->node->get_logger(), "Searching for the target colour (hue %.0f-%.0f)...",
                    this->range.hue_min, this->range.hue_max);
    return NodeStatus::RUNNING;
}

NodeStatus ApproachColorBehaviour::onRunning()
{
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - this->start_time).count() > this->timeout_s)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Timed out after %.0f s without reaching the target", this->timeout_s);
        this->onHalted();
        return NodeStatus::FAILURE;
    }

    color_detector::Blob blob;
    bool fresh;
    double distance;
    std::string source, model_info;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        // The learning node's decision while it is sending; else the local classifier
        if (this->use_learning_node && (now - this->node_msg_time) < 1500ms)
        {
            blob = this->node_blob;
            fresh = true;
            source = this->node_ready ? "learning node" : "learning node (no model yet: searching to learn)";
            if (this->node_ready)
                model_info = " (model v" + std::to_string(this->node_model_version) + ", learned from " +
                             std::to_string(this->node_labelled_frames) + " frames)";
        }
        else
        {
            blob = this->latest_blob;
            fresh = (now - this->latest_blob_time) < 1500ms;  // no recent image -> treat as not seen
            source = "hand-tuned colour range";
        }
        distance = ((now - this->distance_time) < 2s) ? this->distance_to_target : -1.0;
    }
    if (source != this->active_source)
    {
        RCLCPP_INFO(this->node->get_logger(), "Finding the table with: %s%s", source.c_str(), model_info.c_str());
        this->active_source = source;
    }
    if (fresh && blob.found)
    {
        this->last_found_time = now;
        this->last_center_x = blob.center_x;
    }
    const double since_found_s = std::chrono::duration<double>(now - this->last_found_time).count();
    const double last_center_x = this->last_center_x;

    // Arrived? (distance comes from Gazebo, see the class comment)
    if (distance >= 0.0 && distance <= this->stop_distance)
    {
        RCLCPP_INFO(this->node->get_logger(), "Arrived: %.2f m from '%s'", distance, this->target_model.c_str());
        this->onHalted();
        return NodeStatus::SUCCESS;
    }
    if (distance < 0.0 && std::chrono::duration<double>(now - this->start_time).count() > 5.0)
    {
        RCLCPP_ERROR(this->node->get_logger(), "No pose for '%s' or '%s' on /gazebo/model_states, cannot tell when we have arrived",
                     this->target_model.c_str(), this->robot_model.c_str());
        this->onHalted();
        return NodeStatus::FAILURE;
    }

    if (fresh && blob.found)
    {
        // Image x grows to the right, a positive angular.z turns left -> negative gain
        const double angular = -this->turn_gain * blob.center_x;
        // Slow down over the last 0.3 m so that the robot does not coast past the stopping point
        const double speed = distance >= 0.0
            ? std::min(this->forward_speed, std::max(0.05, 0.4 * (distance - this->stop_distance) + 0.05))
            : this->forward_speed;
        const double linear = std::fabs(blob.center_x) < 0.25 ? speed : 0.0;  // turn first if far off-centre
        this->drive(linear, angular);
        RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 1000,
                             "Approaching: %.2f m to go (stop at %.2f m), colour covers %.1f%% of the image, offset %.2f",
                             distance, this->stop_distance, blob.area_fraction * 100.0, blob.center_x);
    }
    else if (since_found_s < 1.5)
    {
        // The colour just dropped out of view (e.g. the table top leaves the bottom of the image
        // when we are close, or one image was missed): keep going straight if we were heading at it,
        // otherwise wait, instead of spinning away
        this->drive(std::fabs(last_center_x) < 0.25 ? this->forward_speed : 0.0, 0.0);
    }
    else
    {
        this->drive(0.0, this->search_speed);
        RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 2000, "Colour not visible, rotating...");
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
