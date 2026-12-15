#ifndef COLOR_DETECTOR_HPP
#define COLOR_DETECTOR_HPP

#include <algorithm>
#include <cstdint>

namespace color_detector
{

/** HSV range: hue in degrees [0, 360), saturation and value in [0, 1]. */
struct ColorRange
{
    double hue_min, hue_max;
    double sat_min, sat_max;
    double val_min, val_max;
};

struct Blob
{
    bool found = false;
    double area_fraction = 0.0;  // fraction of the image covered by matching pixels
    double center_x = 0.0;       // mean x of matching pixels in [-1, 1]; negative is left of centre
};

/** The hand-tuned classifier: true if (h, s, v) lies inside the range. */
struct RangeClassifier
{
    ColorRange range;
    bool operator()(double h, double s, double v) const
    {
        return h >= range.hue_min && h <= range.hue_max && s >= range.sat_min && s <= range.sat_max &&
               v >= range.val_min && v <= range.val_max;
    }
};

inline void rgb_to_hsv(double r, double g, double b, double& h, double& s, double& v)
{
    const double mx = std::max({r, g, b}), mn = std::min({r, g, b}), d = mx - mn;
    v = mx;
    s = mx > 0.0 ? d / mx : 0.0;
    if (d <= 0.0) { h = 0.0; return; }
    if (mx == r)      h = 60.0 * ((g - b) / d);
    else if (mx == g) h = 60.0 * ((b - r) / d + 2.0);
    else              h = 60.0 * ((r - g) / d + 4.0);
    if (h < 0.0) h += 360.0;
}

/**
 * Finds the pixels of a raw 8-bit image (rgb8/bgr8: 3 channels, rgba8/bgra8: 4 channels) that
 * `is_target(hue, sat, val)` accepts (a RangeClassifier, or the learned table_tree::is_table). Only every `stride`-th pixel in x and y is looked at, for speed.
 * `found` is true when at least `min_area_fraction` of the sampled pixels match.
 */
template <typename PixelClassifier>
inline Blob detect(const uint8_t* data, uint32_t width, uint32_t height, uint32_t row_step,
                   int channels, bool bgr, const PixelClassifier& is_target, double min_area_fraction,
                   uint32_t stride = 4)
{
    Blob blob;
    if (!data || width == 0 || height == 0) return blob;

    uint64_t sampled = 0, matched = 0;
    double sum_x = 0.0;
    for (uint32_t y = 0; y < height; y += stride)
    {
        const uint8_t* row = data + static_cast<uint64_t>(y) * row_step;
        for (uint32_t x = 0; x < width; x += stride)
        {
            const uint8_t* p = row + static_cast<uint64_t>(x) * channels;
            double h, s, v;
            rgb_to_hsv(p[bgr ? 2 : 0] / 255.0, p[1] / 255.0, p[bgr ? 0 : 2] / 255.0, h, s, v);
            ++sampled;
            if (is_target(h, s, v))
            {
                ++matched;
                sum_x += x;
            }
        }
    }
    blob.area_fraction = static_cast<double>(matched) / static_cast<double>(sampled);
    if (matched > 0 && blob.area_fraction >= min_area_fraction)
    {
        blob.found = true;
        blob.center_x = (sum_x / matched) / (width / 2.0) - 1.0;
    }
    return blob;
}

/**
 * Draws the detection into an image buffer (same format as detect()): every pixel `is_target` accepts
 * is tinted magenta, the bounding box of those pixels is outlined in green and a white vertical
 * line marks their mean x (the position the robot steers towards).
 */
template <typename PixelClassifier>
inline void annotate(uint8_t* data, uint32_t width, uint32_t height, uint32_t row_step,
                     int channels, bool bgr, const PixelClassifier& is_target)
{
    if (!data || width == 0 || height == 0) return;
    auto set_px = [&](uint32_t x, uint32_t y, uint8_t r, uint8_t g, uint8_t b) {
        uint8_t* p = data + static_cast<uint64_t>(y) * row_step + static_cast<uint64_t>(x) * channels;
        p[bgr ? 2 : 0] = r; p[1] = g; p[bgr ? 0 : 2] = b;
    };

    uint64_t matched = 0;
    double sum_x = 0.0;
    uint32_t min_x = width, max_x = 0, min_y = height, max_y = 0;
    for (uint32_t y = 0; y < height; ++y)
    {
        for (uint32_t x = 0; x < width; ++x)
        {
            uint8_t* p = data + static_cast<uint64_t>(y) * row_step + static_cast<uint64_t>(x) * channels;
            double h, s, v;
            rgb_to_hsv(p[bgr ? 2 : 0] / 255.0, p[1] / 255.0, p[bgr ? 0 : 2] / 255.0, h, s, v);
            if (is_target(h, s, v))
            {
                // 40% original + 60% magenta (255, 0, 255); R and B are the same so the channel order does not matter
                p[0] = static_cast<uint8_t>(p[0] * 0.4 + 153);
                p[1] = static_cast<uint8_t>(p[1] * 0.4);
                p[2] = static_cast<uint8_t>(p[2] * 0.4 + 153);
                ++matched;
                sum_x += x;
                min_x = std::min(min_x, x); max_x = std::max(max_x, x);
                min_y = std::min(min_y, y); max_y = std::max(max_y, y);
            }
        }
    }
    if (matched < 50) return;  // nothing worth outlining

    for (uint32_t x = min_x; x <= max_x; ++x)
        for (uint32_t t = 0; t < 2; ++t)
        {
            set_px(x, std::min(min_y + t, height - 1), 0, 255, 0);
            set_px(x, max_y >= t ? max_y - t : 0, 0, 255, 0);
        }
    for (uint32_t y = min_y; y <= max_y; ++y)
        for (uint32_t t = 0; t < 2; ++t)
        {
            set_px(std::min(min_x + t, width - 1), y, 0, 255, 0);
            set_px(max_x >= t ? max_x - t : 0, y, 0, 255, 0);
        }
    const uint32_t cx = static_cast<uint32_t>(sum_x / matched);
    for (uint32_t y = min_y; y <= max_y; ++y) set_px(cx, y, 255, 255, 255);
}

}  // namespace color_detector

#endif
