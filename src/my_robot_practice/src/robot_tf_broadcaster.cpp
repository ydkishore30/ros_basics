#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <chrono>
#include <cmath>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2/LinearMath/Quaternion.hpp"

using namespace std::chrono_literals;

namespace my_robot_practice {

class RobotTFBroadcaster : public rclcpp::Node
{
public:
    explicit RobotTFBroadcaster(const rclcpp::NodeOptions & options)
    : Node("robot_tf_broadcaster", options)
    {
        RCLCPP_INFO(this->get_logger(), "RobotTFBroadcaster has been started.");

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Create a timer that broadcasts odom -> base_link every 100 ms
        timer_ = this->create_wall_timer(
            100ms,
            [this]()
            {
                // timer lo
                geometry_msgs::msg::TransformStamped t;
                t.header.stamp = now();
                t.header.frame_id = "odom";
                t.child_frame_id = "base_link";
                // timer lo
                yaw_ += 0.01;
                x_ += 0.01 * std::cos(yaw_);     // prati tick 1 cm mundu (robot face chese direction lo)
                y_ += 0.01 * std::sin(yaw_);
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
    double x_{0.0};
    double y_{0.0};
    double yaw_{0.0};


    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace my_robot_practice

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_robot_practice::RobotTFBroadcaster)
