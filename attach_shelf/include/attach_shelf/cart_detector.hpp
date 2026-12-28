#pragma once

#include "geometry_msgs/msg/point.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace attach_shelf {
struct CartDetection
{
    bool detected = false;
    geometry_msgs::msg::Point center;
    geometry_msgs::msg::Point left_leg;
    geometry_msgs::msg::Point right_leg;
};

CartDetection detect_cart(const sensor_msgs::msg::LaserScan &scan);
}
