#include "tiago_the_explorer/behaviours/save_image_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include "tiago_the_explorer/color_detector.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <vector>

namespace
{

uint32_t crc32(const uint8_t* data, size_t len, uint32_t crc = 0xFFFFFFFFu)
{
    static uint32_t table[256];
    static bool initialised = false;
    if (!initialised)
    {
        for (uint32_t i = 0; i < 256; ++i)
        {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k)
            {
                c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            }
            table[i] = c;
        }
        initialised = true;
    }
    for (size_t i = 0; i < len; ++i)
    {
        crc = table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
    }
    return crc;
}

void put_be32(std::vector<uint8_t>& out, uint32_t v)
{
    out.push_back(v >> 24);
    out.push_back(v >> 16);
    out.push_back(v >> 8);
    out.push_back(v);
}

void put_chunk(std::vector<uint8_t>& out, const char type[4], const std::vector<uint8_t>& data)
{
    put_be32(out, data.size());
    std::vector<uint8_t> body(type, type + 4);
    body.insert(body.end(), data.begin(), data.end());
    out.insert(out.end(), body.begin(), body.end());
    put_be32(out, crc32(body.data(), body.size()) ^ 0xFFFFFFFFu);
}

/**
 * Encodes 8-bit raw scanlines (each prefixed with filter byte 0) as an uncompressed PNG.
 * No compression keeps this dependency free (no zlib / OpenCV), at the cost of file size.
 */
std::vector<uint8_t> encode_png(uint32_t width, uint32_t height, uint8_t color_type, const std::vector<uint8_t>& raw)
{
    std::vector<uint8_t> png = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};

    std::vector<uint8_t> ihdr;
    put_be32(ihdr, width);
    put_be32(ihdr, height);
    ihdr.insert(ihdr.end(), {8, color_type, 0, 0, 0});
    put_chunk(png, "IHDR", ihdr);

    // zlib stream made of "stored" (uncompressed) deflate blocks
    std::vector<uint8_t> z = {0x78, 0x01};
    size_t pos = 0;
    do
    {
        const size_t n = std::min<size_t>(65535, raw.size() - pos);
        const bool last = pos + n >= raw.size();
        z.push_back(last ? 1 : 0);
        z.push_back(n & 0xFF);
        z.push_back(n >> 8);
        z.push_back(~n & 0xFF);
        z.push_back((~n >> 8) & 0xFF);
        z.insert(z.end(), raw.begin() + pos, raw.begin() + pos + n);
        pos += n;
    } while (pos < raw.size());

    uint32_t a = 1, b = 0;
    for (uint8_t byte : raw)
    {
        a = (a + byte) % 65521;
        b = (b + a) % 65521;
    }
    put_be32(z, (b << 16) | a);
    put_chunk(png, "IDAT", z);
    put_chunk(png, "IEND", {});
    return png;
}

}  // namespace

SaveImageBehaviour::SaveImageBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{}

PortsList SaveImageBehaviour::providedPorts()
{
    return { InputPort<sensor_msgs::msg::Image>("image"),
             InputPort<std::string>("output_dir", "/tmp/tiago_camera", "Directory to save images into"),
             InputPort<std::string>("filename", "latest.png", "File name (overwritten on every save)"),
             InputPort<bool>("keep_history", false, "Save as <stamp>.png instead of overwriting filename"),
             InputPort<double>("min_period_s", 1.0, "Save at most once per this many seconds"),
             InputPort<bool>("annotate", false, "Draw the detection of the table colour into the image"),
             InputPort<double>("hue_min", 35.0, "Lowest hue of the table colour (degrees)"),
             InputPort<double>("hue_max", 48.0, "Highest hue of the table colour (degrees)"),
             InputPort<double>("sat_min", 0.40, "Lowest saturation of the table colour (0-1)"),
             InputPort<double>("sat_max", 0.68, "Highest saturation of the table colour (0-1)"),
             InputPort<double>("val_min", 0.45, "Lowest value of the table colour (0-1)"),
             InputPort<double>("val_max", 0.72, "Highest value of the table colour (0-1)") };
}

NodeStatus SaveImageBehaviour::tick()
{
    double min_period_s = 1.0;
    this->getInput("min_period_s", min_period_s);
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - this->last_save).count() < min_period_s)
    {
        return NodeStatus::SUCCESS;  // saved recently, nothing to do
    }

    sensor_msgs::msg::Image img;
    std::string output_dir, filename;
    bool keep_history = false;
    if (!this->getInput("image", img))
    {
        return NodeStatus::FAILURE;
    }
    this->getInput("output_dir", output_dir);
    this->getInput("filename", filename);
    this->getInput("keep_history", keep_history);

    int channels_in, channels_out;
    uint8_t color_type;
    bool swap_rb = false;
    if (img.encoding == "rgb8")        { channels_in = 3; channels_out = 3; color_type = 2; }
    else if (img.encoding == "bgr8")   { channels_in = 3; channels_out = 3; color_type = 2; swap_rb = true; }
    else if (img.encoding == "rgba8")  { channels_in = 4; channels_out = 3; color_type = 2; }
    else if (img.encoding == "bgra8")  { channels_in = 4; channels_out = 3; color_type = 2; swap_rb = true; }
    else if (img.encoding == "mono8")  { channels_in = 1; channels_out = 1; color_type = 0; }
    else
    {
        RCLCPP_WARN_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 5000,
                             "Cannot save image with unsupported encoding '%s'", img.encoding.c_str());
        return NodeStatus::FAILURE;
    }
    if (img.width == 0 || img.height == 0 || img.step < img.width * channels_in || img.data.size() < img.step * img.height)
    {
        RCLCPP_WARN(this->node->get_logger(), "Received an empty or malformed image; not saving");
        return NodeStatus::FAILURE;
    }

    bool annotate = false;
    this->getInput("annotate", annotate);
    if (annotate && channels_in >= 3)
    {
        color_detector::ColorRange range = { 35.0, 48.0, 0.40, 0.68, 0.45, 0.72 };
        this->getInput("hue_min", range.hue_min);
        this->getInput("hue_max", range.hue_max);
        this->getInput("sat_min", range.sat_min);
        this->getInput("sat_max", range.sat_max);
        this->getInput("val_min", range.val_min);
        this->getInput("val_max", range.val_max);
        color_detector::annotate(img.data.data(), img.width, img.height, img.step, channels_in, swap_rb, range);
    }

    std::vector<uint8_t> raw;
    raw.reserve((img.width * channels_out + 1) * img.height);
    for (uint32_t row = 0; row < img.height; ++row)
    {
        raw.push_back(0);  // PNG filter type "none"
        const uint8_t* src = img.data.data() + row * img.step;
        for (uint32_t col = 0; col < img.width; ++col, src += channels_in)
        {
            if (channels_out == 1)
            {
                raw.push_back(src[0]);
            }
            else
            {
                raw.push_back(src[swap_rb ? 2 : 0]);
                raw.push_back(src[1]);
                raw.push_back(src[swap_rb ? 0 : 2]);
            }
        }
    }
    const std::vector<uint8_t> png = encode_png(img.width, img.height, color_type, raw);

    if (keep_history)
    {
        filename = std::to_string(img.header.stamp.sec) + "_" + std::to_string(img.header.stamp.nanosec) + ".png";
    }

    try
    {
        std::filesystem::create_directories(output_dir);
        const std::filesystem::path final_path = std::filesystem::path(output_dir) / filename;
        // Write to a temporary file and rename so that image viewers never see a partial file
        const std::filesystem::path tmp_path = final_path.string() + ".tmp";
        {
            std::ofstream out(tmp_path, std::ios::binary);
            out.write(reinterpret_cast<const char*>(png.data()), png.size());
            if (!out)
            {
                throw std::runtime_error("could not write " + tmp_path.string());
            }
        }
        std::filesystem::rename(tmp_path, final_path);
        this->last_save = now;
        RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 5000,
                             "Saved %ux%u camera image to %s", img.width, img.height, final_path.c_str());
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Failed to save image: %s", e.what());
        return NodeStatus::FAILURE;
    }
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(SaveImageBehaviour, "SaveImageBehaviour");
