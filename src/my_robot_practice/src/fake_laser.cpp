#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <chrono>
#include <cmath>
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

namespace my_robot_practice {

class FakeLaser : public rclcpp::Node
{
public:
    explicit FakeLaser(const rclcpp::NodeOptions & options)
    : Node("fake_laser", options)
    {
        RCLCPP_INFO(this->get_logger(), "FakeLaser Node  has been started.");
        auto qos = rclcpp::SensorDataQoS();  
        scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", qos);


        timer_ = this->create_wall_timer(
            100ms,
            [this]()
            {
                auto msg = sensor_msgs::msg::LaserScan();
                msg.header.stamp = this->get_clock()->now();
                msg.header.frame_id = "laser";
                msg.angle_increment = 2*M_PI / 360.0;
                msg.range_min = 0.12;
                msg.range_max = 12.0;
                msg.angle_min = -M_PI;
                msg.angle_max = msg.angle_min + 359 * msg.angle_increment;  
                msg.ranges.resize(360);
                for (size_t i = 0; i < msg.ranges.size(); i++)
                {
                    if(i >= 170 && i <= 190){
                        msg.ranges[i] = 1.0;
                    } else {
                        msg.ranges[i] = 3.0;
                    }

                }
                msg.ranges[180] = 0.4;
                msg.ranges[181] = std::numeric_limits<float>::infinity();
                msg.ranges[0] = 0.1;
                scan_pub_->publish(msg);
                
            });
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
};

}  // namespace my_robot_practice

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_robot_practice::FakeLaser)
