#include "attach_shelf/pre_approach_base.hpp"
#include <memory>

class PreApproach : public attach_shelf::PreApproachBase
{
    private:
        void on_complete() override { rclcpp::shutdown(); }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PreApproach>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
