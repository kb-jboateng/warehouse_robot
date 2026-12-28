#include "attach_shelf/cart_detector.hpp"
#include "attach_shelf/constants.hpp"
#include "attach_shelf/robot_driver.hpp"
#include "attach_shelf/srv/go_to_loading.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <cmath>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

using attach_shelf::CartDetection;
using attach_shelf::RobotDirection;
namespace constants = attach_shelf::constants;

enum class MoveState { Approaching, MovingForward };

class ApproachService : public rclcpp::Node
{
    using Buffer = tf2_ros::Buffer;
    using String = std_msgs::msg::String;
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

            tf_buffer_ = std::make_shared<Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<TransformListener>(*tf_buffer_);
            static_broadcaster_ = std::make_shared<StaticTransformBroadcaster>(this);

            laser_subscriber_ = this->create_subscription<LaserScan>(
                constants::scan,
                attach_shelf::scan_qos(),
                std::bind(&ApproachService::laserscan_callback, this, std::placeholders::_1)
            );

            elevator_publisher_ = this->create_publisher<String>(constants::elevator_up, 10);
        }
    
    private:
        attach_shelf::RobotDriver driver_{*this};
        MoveState move_state_;
        LaserScan latest_scan_;
        CartDetection cart_detection_;
        std::shared_ptr<Buffer> tf_buffer_;
        rclcpp::TimerBase::SharedPtr timer_;
        std::shared_ptr<TransformListener> tf_listener_;
        rclcpp::Service<GoToLoading>::SharedPtr service_;
        std::shared_ptr<rmw_request_id_t> pending_request_;
        std::chrono::steady_clock::time_point deadline_;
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

            auto cart_detection = attach_shelf::detect_cart(latest_scan_);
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
            driver_.drive(RobotDirection::Stop);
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
                driver_.drive(RobotDirection::Stop);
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

            driver_.drive(RobotDirection::Forward);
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
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ApproachService>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
