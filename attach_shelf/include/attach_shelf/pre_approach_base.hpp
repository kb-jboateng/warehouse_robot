#pragma once

#include "attach_shelf/robot_driver.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace attach_shelf {
class PreApproachBase : public rclcpp::Node
{
    using Odometry = nav_msgs::msg::Odometry;
    using LaserScan = sensor_msgs::msg::LaserScan;

    public:
        PreApproachBase();

    protected:
        virtual void on_complete() = 0;

    private:
        enum class State { Approaching, Turning, Done };

        void laserscan_callback(const LaserScan::SharedPtr msg);
        void odom_callback(const Odometry::SharedPtr msg);

        RobotDriver driver_{*this};
        State state_ = State::Approaching;
        bool has_target_ = false;
        double obstacle_distance_, heading_degrees_, target_;
        rclcpp::Subscription<Odometry>::SharedPtr odom_subscriber_;
        rclcpp::Subscription<LaserScan>::SharedPtr laser_subscriber_;
};
}
