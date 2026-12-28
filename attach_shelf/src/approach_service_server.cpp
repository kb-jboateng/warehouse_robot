#include "geometry_msgs/msg/detail/point__struct.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cmath>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/utilities.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <tf2_ros/buffer.h>
#include <tf2/utils.h>
#include <tf2_ros/transform_listener.h>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "std_msgs/msg/string.hpp"
#include <tf2_ros/static_transform_broadcaster.h>
#include "attach_shelf/srv/go_to_loading.hpp"

using Point = geometry_msgs::msg::Point;

namespace constants {
    const std::string odom = "odom";
    const std::string scan = "/scan";
    const std::string cmd_level = "/cmd_vel";
    const std::string cart_frame = "cart_frame";
    const std::string elevator_up = "/elevator_up";
    const std::string base_link = "robot_base_link";
    const std::string service_name = "/approach_shelf";
    const std::string elevator_down = "/elevator_down";
};

struct CartDetection
{
    bool detected = false;
    Point center;
    Point left_leg;
    Point right_leg;
};

enum ServiceState { Success, Failure };
enum class RobotDirection { Forward, Left, Right, Stop };
enum class MoveState { Approaching, MovingForward };

class ApproachService : public rclcpp::Node
{
    using Buffer = tf2_ros::Buffer;
    using String = std_msgs::msg::String;
    using Twist = geometry_msgs::msg::Twist;
    using LaserScan = sensor_msgs::msg::LaserScan;
    using GoToLoading = attach_shelf::srv::GoToLoading;
    using TransformListener = tf2_ros::TransformListener;
    using StaticTransformBroadcaster = tf2_ros::StaticTransformBroadcaster;

    public:
        ApproachService() : Node("approach_service")
        {
            service_ = this->create_service<GoToLoading>(
                constants::service_name, std::bind(&ApproachService::approach_callback, this,
                                        std::placeholders::_1, std::placeholders::_2));

            RCLCPP_INFO(this->get_logger(), "Service Server Ready");

            auto qos = rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::Reliable);

            // tf setup
            tf_buffer_ = std::make_shared<Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<TransformListener>(*tf_buffer_);
            static_broadcaster_ = std::make_shared<StaticTransformBroadcaster>(this);

            // scan subscriber
            laser_subscriber_ = this->create_subscription<LaserScan>(
                constants::scan,
                qos,
                std::bind(&ApproachService::laserscan_callback, this, std::placeholders::_1)
            );

            //publisher
            cmd_publisher_ = this->create_publisher<Twist>(constants::cmd_level, 10);
            elevator_publisher_ = this->create_publisher<String>(constants::elevator_up, 10);
        }
    
    private:
        MoveState move_state_;
        LaserScan latest_scan_;
        CartDetection cart_detection_;
        std::shared_ptr<Buffer> tf_buffer_;
        rclcpp::TimerBase::SharedPtr timer_;
        std::shared_ptr<TransformListener> tf_listener_;
        rclcpp::Service<GoToLoading>::SharedPtr service_;
        std::shared_ptr<rmw_request_id_t> pending_request_;
        std::chrono::steady_clock::time_point deadline_;
        rclcpp::Publisher<Twist>::SharedPtr cmd_publisher_;
        rclcpp::Publisher<String>::SharedPtr elevator_publisher_;
        rclcpp::Subscription<LaserScan>::SharedPtr laser_subscriber_;
        std::shared_ptr<StaticTransformBroadcaster> static_broadcaster_;

        void approach_callback(const std::shared_ptr<rmw_request_id_t> header,
                                const std::shared_ptr<GoToLoading::Request> request)
        {
            RCLCPP_INFO(this->get_logger(), "Request Received");
            if (!request->attach_to_shelf) {
                respond(*header, false);
                return;
            }

            auto cart_detection = detect_cart(latest_scan_);
            if (!cart_detection.detected || !publish_cart_frame(cart_detection)) {
                respond(*header, false);
                return;
            }

            pending_request_ = header;
            start_approach();
        }

        void respond(rmw_request_id_t &header, bool complete)
        {
            GoToLoading::Response response;
            response.complete = complete;
            service_->send_response(header, response);
        }

        void finish_approach(bool complete)
        {
            direct_robot(RobotDirection::Stop);
            timer_->cancel();
            respond(*pending_request_, complete);
            pending_request_.reset();
        }

        void laserscan_callback(const LaserScan::SharedPtr msg)
        {
            latest_scan_ = *msg;
        }

        void start_approach()
        {
            move_state_ = MoveState::Approaching;
            deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(30);
            timer_ = create_wall_timer(
                std::chrono::milliseconds(100),
                [this]() { move_to_cart(); });
        }

        void move_to_cart()
        {
            if (std::chrono::steady_clock::now() > deadline_) {
                RCLCPP_ERROR(get_logger(), "Approach timed out");
                finish_approach(false);
                return;
            }

            double x = 0.0;
            try {
                x = tf_buffer_->lookupTransform(constants::cart_frame, constants::base_link, tf2::TimePointZero)
                        .transform.translation.x;
            } catch (const tf2::TransformException & e) {
                RCLCPP_WARN(get_logger(), "%s", e.what());
                direct_robot(RobotDirection::Stop);
                return;
            }

            if (move_state_ == MoveState::Approaching && x >= 0.0) {
                move_state_ = MoveState::MovingForward;
            }
            if (move_state_ == MoveState::MovingForward && x >= 0.30) {
                elevator_publisher_->publish(String());
                finish_approach(true);
                return;
            }

            direct_robot(RobotDirection::Forward);
        }

        bool publish_cart_frame(const CartDetection &detection)
        {
            const double dx = detection.left_leg.x - detection.right_leg.x;
            const double dy = detection.left_leg.y - detection.right_leg.y;
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, std::atan2(dy, dx) - M_PI_2);

            geometry_msgs::msg::PoseStamped in_laser, in_odom;
            in_laser.header = latest_scan_.header;
            in_laser.pose.position = detection.center;
            in_laser.pose.orientation = tf2::toMsg(q);

            try {
                in_odom = tf_buffer_->transform(in_laser, constants::odom);
            } catch (const tf2::TransformException & e) {
                RCLCPP_WARN(get_logger(), "%s", e.what());
                return false;
            }

            tf2::Quaternion level;
            level.setRPY(0.0, 0.0, tf2::getYaw(in_odom.pose.orientation));

            geometry_msgs::msg::TransformStamped t;
            t.header = in_odom.header;
            t.child_frame_id = constants::cart_frame;
            t.transform.translation.x = in_odom.pose.position.x;
            t.transform.translation.y = in_odom.pose.position.y;
            t.transform.rotation = tf2::toMsg(level);
            static_broadcaster_->sendTransform(t);
            return true;
        }

        CartDetection detect_cart(const LaserScan &scan)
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

        Point to_point(const LaserScan &scan, size_t index)
        {
            const float range = scan.ranges[index];
            const float angle = scan.angle_min + index * scan.angle_increment;

            Point point;
            point.x = range * std::cos(angle);
            point.y = range * std::sin(angle);
            return point;
        }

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

            cmd_publisher_->publish(action);
        }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ApproachService>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}