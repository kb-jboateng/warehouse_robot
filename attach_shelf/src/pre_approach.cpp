#include <memory>
#include <rclcpp/rclcpp.hpp>

enum class RobotDirection { Forward, Left, Right, Stop };

class PreApprach : public rclcpp::Node {
  using Twist = geometry_msgs::msg::Twist;
  using Odometry = nav_msgs::msg::Odometry;

public:
  PreApprach() : Node("pre_approach_bode") {}

private:
  void direct_robot(RobotDirection direction) {
    auto action = Twist();

    if (direction == RobotDirection::Forward) {
      action.linear.x = 0.2;
      action.angular.z = 0.0;
    } else if (direction == RobotDirection::Right ||
               direction == RobotDirection::Left) {
      action.angular.z = direction == RobotDirection::Right ? -0.5 : 0.5;
    } else if (direction == RobotDirection::Stop) {
      action.linear.x = 0.0;
      action.angular.z = 0.0;
    } else {
      RCLCPP_ERROR(this->get_logger(), "Robot direction action not supported");
    }

    robot_publisher_->publish(action);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PreApprach>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
