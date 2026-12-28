#pragma once

#include <string>
#include "rclcpp/qos.hpp"

namespace attach_shelf {
namespace constants {
    const std::string odom = "odom";
    const std::string odom_topic = "/odom";
    const std::string scan = "/scan";
    const std::string cmd_vel = "/cmd_vel";
    const std::string elevator_up = "/elevator_up";
    const std::string cart_frame = "cart_frame";
    const std::string base_link = "robot_base_link";
    const std::string service_name = "/approach_shelf";
}

namespace params {
    const std::string obstacle = "obstacle";
    const std::string degrees = "degrees";
    const std::string final_approach = "final_approach";
}

inline rclcpp::QoS scan_qos()
{
    return rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::Reliable);
}
}
