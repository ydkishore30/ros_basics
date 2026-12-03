#include <chrono>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class CrashDemo : public rclcpp::Node
{
public:
    CrashDemo() : Node("crash_demo")
    {
        timer_ = create_wall_timer(1s, [this]() { tick(); });
    }

private:
    void tick()
    {
        count_++;
        RCLCPP_INFO(get_logger(), "tick %d", count_);

        auto msg = std::make_unique<std_msgs::msg::String>();
        msg->data = "hello";

        if (count_ == 3) {
            auto other = std::move(msg);   // ownership వెళ్ళిపోయింది
        }

        if (msg){
         RCLCPP_INFO(get_logger(), "data: %s", msg->data.c_str());
        }
    }

    rclcpp::TimerBase::SharedPtr timer_;
    int count_{0};
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CrashDemo>());
    rclcpp::shutdown();
    return 0;
}