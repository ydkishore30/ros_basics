#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <chrono>
#include <cmath>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <algorithm>


using namespace std::chrono_literals;

namespace my_robot_practice {

class FakeRobot : public rclcpp::Node
{
public:
    explicit FakeRobot(const rclcpp::NodeOptions & options)
    : Node("fake_robot", options)
    {
        RCLCPP_INFO(this->get_logger(), "FakeRobot Node  has been started.");
        auto qos = rclcpp::QoS(10).reliable();  // Use SensorData QoS for sensor data
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        last_cmd_time_ = this->now();
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", qos, [this](const geometry_msgs::msg::Twist::SharedPtr msg)
        {   
            v_ = std::clamp(msg->linear.x, kMinV, kMaxV);
            
            w_ = msg -> angular.z;
             stopped_ = false;
            last_cmd_time_ = this->now();
        });




        // Create a timer that broadcasts odom -> base_link every 100 ms
        timer_ = this->create_wall_timer(
            100ms,
            [this]()
            {
                double elapsed = (now() - last_cmd_time_).seconds();

                if (elapsed > 0.5 && stopped_ == false) {
                v_ = 0.0;          // ఆగు
                w_ = 0.0;
                    // warn-once ఇక్కడ
                RCLCPP_WARN(this->get_logger(), "Stopped");stopped_ = true;
                }

                // timer lo
                geometry_msgs::msg::TransformStamped t;
                t.header.stamp = now();
                t.header.frame_id = "odom";
                t.child_frame_id = "base_link";
                // timer lo
                yaw_ += w_ * kDt;
                x_   += v_ * std::cos(yaw_) * kDt;
                y_   += v_ * std::sin(yaw_) * kDt;
                t.transform.translation.x = x_;
                t.transform.translation.y = y_;

                // timer లో
                tf2::Quaternion q;
                q.setRPY(0, 0, yaw_);
                t.transform.rotation.x = q.x();
                t.transform.rotation.y = q.y();
                t.transform.rotation.z = q.z();
                t.transform.rotation.w = q.w();
                tf_broadcaster_->sendTransform(t);
            });
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Time last_cmd_time_;
    double x_{0.0};
    double y_{0.0};
    double yaw_{0.0};
    static constexpr double kDt = 0.1;   // 100 ms
    double v_{0.0f};
    double w_{0.0f};
    bool stopped_{false};
    static constexpr double kMaxV = 1.0;    // ముందుకు గరిష్ట వేగం (m/s)
    static constexpr double kMinV = -0.5;   // వెనక్కి గరిష్ట వేగం (m/s)
    static constexpr double kMaxW = 1.0;    // తిరిగే గరిష్ట వేగం (rad/s)
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

};

}  // namespace my_robot_practice

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_robot_practice::FakeRobot)
