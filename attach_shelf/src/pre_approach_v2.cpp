#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <cmath>
#include "attach_shelf/srv/go_to_loading.hpp"

using namespace std::chrono_literals;
enum class State { Approaching, Turning, Done };
enum class RobotDirection { Forward, Left, Right, Stop };
namespace param_constants {
    const std::string obstacle = "obstacle";
    const std::string degrees = "degrees";
    const std::string final_approach = "final_approach";
};

class PreApproach : public rclcpp::Node {
    using Twist = geometry_msgs::msg::Twist;
    using Odometry = nav_msgs::msg::Odometry;
    using LaserScan = sensor_msgs::msg::LaserScan;
    using GoToLoading = attach_shelf::srv::GoToLoading;

    public:
        PreApproach() : Node("pre_approach_node")
        {
            this->declare_parameter<double>(param_constants::degrees, 1.0);
            this->declare_parameter<double>(param_constants::obstacle, 1.0);
            this->declare_parameter<bool>(param_constants::final_approach, true);

            heading_degrees_ = this->get_parameter(param_constants::degrees).as_double();
            obstacle_distance_ = this->get_parameter(param_constants::obstacle).as_double();
            attempt_final_approach_ = this->get_parameter(param_constants::final_approach).as_bool();

            std::string service_name = "/approach_shelf";
            client_ = this->create_client<GoToLoading>(service_name);

            // Wait for the service to be available (checks every second)
            while (!client_->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
                    return;
                }
            }

            auto qos = rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::Reliable);

            // scan subscriber
            laser_subscriber_ = this->create_subscription<LaserScan>(
                "/scan",
                qos,
                std::bind(&PreApproach::laserscan_callback, this, std::placeholders::_1)
            );

            // odom subscriber
            odom_subscriber_ = this->create_subscription<Odometry>(
                "/odom",
                qos,
                std::bind(&PreApproach::odom_callback, this, std::placeholders::_1)
            );

            // cmd_vel publisher
            publisher_ = this->create_publisher<Twist>("/cmd_vel", 10);
        }

    private:
        bool has_target_ = false;
        bool attempt_final_approach_;
        State state_ = State::Approaching;
        double obstacle_distance_, heading_degrees_, target_;
        rclcpp::Client<GoToLoading>::SharedPtr client_;
        rclcpp::Publisher<Twist>::SharedPtr publisher_;
        rclcpp::Subscription<Odometry>::SharedPtr odom_subscriber_;
        rclcpp::Subscription<LaserScan>::SharedPtr laser_subscriber_;

        void laserscan_callback(const LaserScan::SharedPtr msg) {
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
                direct_robot(RobotDirection::Stop);
                RCLCPP_WARN(this->get_logger(), "No valid front reading");
                return;
            }

            // move forward until obstacle distance then stop
            if (min_front > obstacle_distance_) {
                direct_robot(RobotDirection::Forward);
            } else {
                state_ = State::Turning;
                RCLCPP_INFO(this->get_logger(), "Stopping and switching to Turning state");
                direct_robot(RobotDirection::Stop);
            }
        }

        void odom_callback(const Odometry::SharedPtr msg) {
            if (state_ != State::Turning) return;
            auto &o = msg->pose.pose.orientation;

            tf2::Quaternion q(o.x, o.y, o.z, o.w);
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

            if (!has_target_) {
                target_ = yaw + deg_to_rad(heading_degrees_);
                has_target_ = true;
            }

            // turn using to degrees provided
            const double angle = target_ - yaw;
            const double angle_difference = std::atan2(std::sin(angle), std::cos(angle));
            const float tolerance = deg_to_rad(0.2);

            if (std::abs(angle_difference) > tolerance) {
                direct_robot(angle_difference < 0 ? RobotDirection::Right
                                              : RobotDirection::Left);
            } else {
                direct_robot(RobotDirection::Stop);
                state_ = State::Done;
                RCLCPP_INFO(this->get_logger(), "Pre-approach complete");
                if (attempt_final_approach_) 
                    attempt_final_approach();
                else
                    rclcpp::shutdown();
            }
        }

        void attempt_final_approach()
        {
            auto request = std::make_shared<GoToLoading::Request>();
            request->attach_to_shelf = true;
            
            RCLCPP_INFO(this->get_logger(), "Approach Request Sent");
            client_->async_send_request(
                request,
                [this](rclcpp::Client<GoToLoading>::SharedFuture future) {
                    auto completed = future.get()->complete;
                    RCLCPP_INFO(this->get_logger(), "Approach Request Received: %s", completed ? "True" : "False");
                    rclcpp::shutdown();
                });
        }

        static double deg_to_rad(double degrees) { return degrees * M_PI / 180.0; }

        void direct_robot(RobotDirection direction) {
            auto action = Twist();
            const double turn_vel = 0.2;

            if (direction == RobotDirection::Forward) {
                action.linear.x = 0.4;
                action.angular.z = 0.0;
            } else if (direction == RobotDirection::Right ||
                    direction == RobotDirection::Left) {
                action.linear.x = 0.0;
                action.angular.z = direction == RobotDirection::Right ? -turn_vel : turn_vel;
            } else if (direction == RobotDirection::Stop) {
                action.linear.x = 0.0;
                action.angular.z = 0.0;
            } else {
                RCLCPP_ERROR(this->get_logger(), "Robot direction action not supported");
            }

            publisher_->publish(action);
        }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PreApproach>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
