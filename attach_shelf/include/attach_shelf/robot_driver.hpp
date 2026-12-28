#pragma once

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

namespace attach_shelf {
enum class RobotDirection { Forward, Left, Right, Stop };

class RobotDriver
{
    public:
        explicit RobotDriver(rclcpp::Node &node);
        void drive(RobotDirection direction);

    private:
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
};
}
