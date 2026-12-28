#include "attach_shelf/pre_approach_base.hpp"
#include "attach_shelf/constants.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace attach_shelf {
namespace {
double deg_to_rad(double degrees) { return degrees * M_PI / 180.0; }
}

PreApproachBase::PreApproachBase() : Node("pre_approach_node")
{
    this->declare_parameter<double>(params::degrees, 1.0);
    this->declare_parameter<double>(params::obstacle, 1.0);

    heading_degrees_ = this->get_parameter(params::degrees).as_double();
    obstacle_distance_ = this->get_parameter(params::obstacle).as_double();

    laser_subscriber_ = this->create_subscription<LaserScan>(
        constants::scan, scan_qos(),
        std::bind(&PreApproachBase::laserscan_callback, this, std::placeholders::_1));

    odom_subscriber_ = this->create_subscription<Odometry>(
        constants::odom_topic, scan_qos(),
        std::bind(&PreApproachBase::odom_callback, this, std::placeholders::_1));
}

void PreApproachBase::laserscan_callback(const LaserScan::SharedPtr msg)
{
    if (state_ != State::Approaching) return;

    bool has_reading = false;
    const double front_limit = M_PI / 6.0;
    float min_front = std::numeric_limits<float>::infinity();

    for (size_t i = 0; i < msg->ranges.size(); ++i) {
        double angle = msg->angle_min + i * msg->angle_increment;
        angle = std::atan2(std::sin(angle), std::cos(angle));

        if (std::abs(angle) > front_limit)
            continue;

        const float r = msg->ranges[i];
        if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max)
            continue;

        has_reading = true;
        min_front = std::min(min_front, r);
    }

    if (!has_reading) {
        driver_.drive(RobotDirection::Stop);
        RCLCPP_WARN(this->get_logger(), "No valid front reading");
        return;
    }

    if (min_front > obstacle_distance_) {
        driver_.drive(RobotDirection::Forward);
    } else {
        state_ = State::Turning;
        RCLCPP_INFO(this->get_logger(), "Stopping and switching to Turning state");
        driver_.drive(RobotDirection::Stop);
    }
}

void PreApproachBase::odom_callback(const Odometry::SharedPtr msg)
{
    if (state_ != State::Turning) return;
    auto &o = msg->pose.pose.orientation;

    tf2::Quaternion q(o.x, o.y, o.z, o.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    if (!has_target_) {
        target_ = yaw + deg_to_rad(heading_degrees_);
        has_target_ = true;
    }

    const double angle = target_ - yaw;
    const double angle_difference = std::atan2(std::sin(angle), std::cos(angle));
    const float tolerance = deg_to_rad(0.2);

    if (std::abs(angle_difference) > tolerance) {
        driver_.drive(angle_difference < 0 ? RobotDirection::Right : RobotDirection::Left);
    } else {
        driver_.drive(RobotDirection::Stop);
        state_ = State::Done;
        RCLCPP_INFO(this->get_logger(), "Pre-approach complete");
        on_complete();
    }
}
}
