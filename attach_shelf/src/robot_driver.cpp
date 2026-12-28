#include "attach_shelf/robot_driver.hpp"
#include "attach_shelf/constants.hpp"

namespace attach_shelf {
RobotDriver::RobotDriver(rclcpp::Node &node)
: publisher_(node.create_publisher<geometry_msgs::msg::Twist>(constants::cmd_vel, 10))
{
}

void RobotDriver::drive(RobotDirection direction)
{
    constexpr double forward_vel = 0.4;
    constexpr double turn_vel = 0.2;
    geometry_msgs::msg::Twist action;

    switch (direction) {
        case RobotDirection::Forward:
            action.linear.x = forward_vel;
            break;
        case RobotDirection::Left:
            action.angular.z = turn_vel;
            break;
        case RobotDirection::Right:
            action.angular.z = -turn_vel;
            break;
        case RobotDirection::Stop:
            break;
    }

    publisher_->publish(action);
}
}
