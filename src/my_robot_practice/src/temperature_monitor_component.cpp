#include "rclcpp/rclcpp.hpp"
#include "my_robot_interfaces/msg/temperature.hpp"
#include <chrono>
#include <memory>

namespace my_robot_practice {
class TemperatureMonitor : public rclcpp::Node
{
public:
    TemperatureMonitor(const rclcpp::NodeOptions & options ) : Node("temperature_monitor",options)
    {
        RCLCPP_INFO(this->get_logger(), "Temperature Monitor Node has been started.");
        auto qos = rclcpp::SensorDataQoS();  // Use SensorData QoS for sensor data
        // Create a subscription to the "temperature" topic
        subscription_ = this->create_subscription<my_robot_interfaces::msg::Temperature>(
            "temperature", qos, [this](const my_robot_interfaces::msg::Temperature::SharedPtr msg) {
                
                
                if (msg->status == last_status_) {
                    return;   // మారలేదు, log చేయకు
                }
                last_status_ = msg->status;

                if (msg->status == "HOT")
                {
                    RCLCPP_ERROR(this->get_logger(), "Temperature is HOT: %.2f C | %s", msg->celsius, msg->status.c_str());
                }
                else if (msg->status == "WARM")
                {
                    RCLCPP_WARN(this->get_logger(), "Temperature is WARM: %.2f C | %s", msg->celsius, msg->status.c_str());
                }
                else
                {
                    RCLCPP_INFO(this->get_logger(), "Temperature is NORMAL: %.2f C | %s", msg->celsius, msg->status.c_str());
                }
                // RCLCPP_INFO(this->get_logger(), "Received temperature: %.2f C | %s", msg->celsius, msg->status.c_str());
            });


    }

private:
    rclcpp::Subscription<my_robot_interfaces::msg::Temperature>::SharedPtr subscription_;
    std::string last_status_;
};

}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_robot_practice::TemperatureMonitor)
