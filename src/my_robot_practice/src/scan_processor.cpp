#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <cmath>
#include <limits>

namespace my_robot_practice {

class ScanProcessor : public rclcpp::Node
{
public:
    explicit ScanProcessor(const rclcpp::NodeOptions & options)
    : Node("scan_processor", options)
    {
        RCLCPP_INFO(this->get_logger(), "ScanProcessor started.");
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
                size_t start = std::lround((-kFront - msg->angle_min) / msg->angle_increment);
                size_t end   = std::lround(( kFront - msg->angle_min) / msg->angle_increment);

                float  min_r = std::numeric_limits<float>::infinity();
                size_t min_i = 0;

                for (size_t i = start; i <= end && i < msg->ranges.size(); ++i) {
                    float r = msg->ranges[i];
                    if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) {
                        continue;   // చెడ్డ reading → వదిలేయ్
                    }
                    if (r < min_r) {
                        min_r = r;
                        min_i = i;
                    }
                }

                if (std::isinf(min_r)) {
                    RCLCPP_WARN(this->get_logger(), "No valid readings in front!");
                    return;
                }

                double angle_deg = (msg->angle_min + min_i * msg->angle_increment) * 180.0 / M_PI;

                if (min_r < kStopDist) {
                    RCLCPP_WARN(this->get_logger(), "STOP! obstacle at %.2f m, angle %.1f deg (index %zu)",
                                min_r, angle_deg, min_i);
                } else {
                    RCLCPP_INFO(this->get_logger(), "Front clear, nearest %.2f m at %.1f deg (index %zu)",
                                min_r, angle_deg, min_i);
                }
            });
    }

private:
    static constexpr double kFront    = 30.0 * M_PI / 180.0;  // ±30°
    static constexpr double kStopDist = 0.5;                  // meters
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

}  // namespace my_robot_practice

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_robot_practice::ScanProcessor)