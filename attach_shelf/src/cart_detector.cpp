#include "attach_shelf/cart_detector.hpp"
#include <cmath>
#include <vector>

namespace attach_shelf {
namespace {
geometry_msgs::msg::Point to_point(const sensor_msgs::msg::LaserScan &scan, size_t index)
{
    const float range = scan.ranges[index];
    const float angle = scan.angle_min + index * scan.angle_increment;

    geometry_msgs::msg::Point point;
    point.x = range * std::cos(angle);
    point.y = range * std::sin(angle);
    return point;
}
}

CartDetection detect_cart(const sensor_msgs::msg::LaserScan &scan)
{
    CartDetection cart;
    constexpr float kIntensityThreshold = 7000.0f;

    if (scan.intensities.empty()) return cart;

    std::vector<geometry_msgs::msg::Point> legs;
    bool on_leg = false;
    size_t start = 0;
    const size_t size = scan.intensities.size();

    for (size_t i = 0; i <= size; ++i) {
        const bool reflective = i < size &&
            scan.intensities[i] >= kIntensityThreshold &&
            std::isfinite(scan.ranges[i]);

        if (reflective && !on_leg) {
            start = i;
        } else if (!reflective && on_leg) {
            legs.push_back(to_point(scan, (start + i - 1) / 2));
        }
        on_leg = reflective;
    }

    if (legs.size() < 2) {
        return cart;
    }

    cart.detected = true;
    cart.right_leg = legs[0];
    cart.left_leg = legs[1];
    cart.center.x = (cart.right_leg.x + cart.left_leg.x) / 2.0;
    cart.center.y = (cart.right_leg.y + cart.left_leg.y) / 2.0;
    return cart;
}
}
