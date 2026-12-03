#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <chrono>
#include <cmath>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "my_robot_practice/diff_drive_math.hpp"

using namespace std::chrono_literals;

namespace my_robot_practice {

class WheelOdometry : public rclcpp::Node
{
public:
    explicit WheelOdometry(const rclcpp::NodeOptions & options)
    : Node("wheel_odometry", options)
    {
        RCLCPP_INFO(this->get_logger(), "WheelOdometry Node  has been started.");
        auto qos = rclcpp::QoS(10).reliable();  // Use SensorData QoS for sensor data
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", qos);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);





        // Create a timer that broadcasts odom -> base_link every 100 ms
        timer_ = this->create_wall_timer(
            100ms,
            [this]()
            {
                left_ticks_ += 410; right_ticks_ += 410;
                long dl_ticks = left_ticks_ - prev_left_;
                long dr_ticks = right_ticks_ - prev_right_;
                prev_left_ = left_ticks_;
                prev_right_ = right_ticks_;
                double d_l = ticksToDistance(dl_ticks, kTicksPerRev, kWheelRadius);
                double d_r = ticksToDistance(dr_ticks, kTicksPerRev, kWheelRadius);
                auto vel = robotVelocity(d_l, d_r, kWheelBase, kDt);
                double v = vel.v;
                double w = vel.w;
                yaw_ += w * kDt;
                tf2::Quaternion q; q.setRPY(0, 0, yaw_);
                x_   += v * std::cos(yaw_) * kDt;
                y_   += v * std::sin(yaw_) * kDt;
                nav_msgs::msg::Odometry odom;
                odom.header.stamp = now();
                odom.header.frame_id = "odom";
                odom.child_frame_id = "base_link";
                odom.pose.pose.position.x = x_;
                odom.pose.pose.position.y = y_;
                odom.pose.pose.orientation.z = q.z();   // x, y, w కూడా
                odom.pose.pose.orientation.w = q.w();
                odom.twist.twist.linear.x = v;
                odom.twist.twist.angular.z = w;
                odom_pub_->publish(odom);
                geometry_msgs::msg::TransformStamped t;
                t.header.stamp = now();
                t.header.frame_id = "odom";
                t.child_frame_id = "base_link";
                t.transform.translation.x = x_;
                t.transform.translation.y = y_;
                t.transform.rotation.x = q.x();
                t.transform.rotation.y = q.y();
                t.transform.rotation.z = q.z();
                t.transform.rotation.w = q.w();
                tf_broadcaster_->sendTransform(t);
            });
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

    double x_{0.0};
    double y_{0.0};
    double yaw_{0.0};
    static constexpr double kWheelRadius = 0.05;    
    static constexpr double kWheelBase = 0.30;   
    static constexpr double kTicksPerRev = 4096;    
    static constexpr double kDt = 0.1;   // 100 ms
    long left_ticks_{0};
    long right_ticks_{0},prev_left_{0},prev_right_{0};
    
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

};

}  // namespace my_robot_practice

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_robot_practice::WheelOdometry)
