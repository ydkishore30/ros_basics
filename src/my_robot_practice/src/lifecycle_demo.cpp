#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "my_robot_interfaces/msg/temperature.hpp"

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class LifecycleDemo : public rclcpp_lifecycle::LifecycleNode
{
public:
    LifecycleDemo() : LifecycleNode("lifecycle_demo")
    {
        RCLCPP_INFO(get_logger(), "Constructor");
    }

    CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
    {
        RCLCPP_INFO(get_logger(), "on_configure");
        publisher_ = this->create_publisher<my_robot_interfaces::msg::Temperature>("temperature", 10);

        return CallbackReturn::SUCCESS;
    }

    // TODO: on_activate, on_deactivate, on_cleanup ఇలాగే రాయండి (ప్రతిదానిలో ఒక log)
    CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
    {
        RCLCPP_INFO(get_logger(), "on_activate");
        publisher_ -> on_activate();
                timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]() {
            auto msg = my_robot_interfaces::msg::Temperature();
            msg.celsius = 25.0;
            publisher_->publish(msg);
            });
        return CallbackReturn::SUCCESS;
        }

    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
    {
        RCLCPP_INFO(get_logger(), "on_deactivate");
            if (timer_) {
        timer_->cancel();   // timer ని వెంటనే ఆపు, ఎవరు పట్టుకున్నా సరే
        timer_.reset();     // తర్వాత మన reference వదులు
    }
        publisher_ -> on_deactivate();
        return CallbackReturn::SUCCESS;
        }
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
    {
        RCLCPP_INFO(get_logger(), "on_cleanup");
        publisher_.reset();
        timer_.reset();
        return CallbackReturn::SUCCESS;
        }

    private:

    rclcpp_lifecycle::LifecyclePublisher<my_robot_interfaces::msg::Temperature>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LifecycleDemo>();
    rclcpp::spin(node->get_node_base_interface());   // ← lifecycle node కి ఇలా
    rclcpp::shutdown();
    return 0;
}