#include "attach_shelf/constants.hpp"
#include "attach_shelf/pre_approach_base.hpp"
#include "attach_shelf/srv/go_to_loading.hpp"
#include <memory>

using namespace std::chrono_literals;
namespace constants = attach_shelf::constants;
namespace params = attach_shelf::params;

class PreApproach : public attach_shelf::PreApproachBase
{
    using GoToLoading = attach_shelf::srv::GoToLoading;

    public:
        PreApproach()
        {
            this->declare_parameter<bool>(params::final_approach, true);
            attempt_final_approach_ = this->get_parameter(params::final_approach).as_bool();

            client_ = this->create_client<GoToLoading>(constants::service_name);

            while (!client_->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
                    return;
                }
            }
        }

    private:
        bool attempt_final_approach_;
        rclcpp::Client<GoToLoading>::SharedPtr client_;

        void on_complete() override
        {
            if (attempt_final_approach_)
                attempt_final_approach();
            else
                rclcpp::shutdown();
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
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PreApproach>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
