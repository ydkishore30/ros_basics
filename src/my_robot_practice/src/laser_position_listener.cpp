#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <chrono>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include <Eigen/Geometry>
#include "tf2_eigen/tf2_eigen.hpp"


using namespace std::chrono_literals;

namespace my_robot_practice {

class LaserPositionListener : public rclcpp::Node
{
public:
    explicit LaserPositionListener(const rclcpp::NodeOptions & options)
    : Node("laser_position_listener", options)
    {
        RCLCPP_INFO(this->get_logger(), "LaserPositionListener has been started.");

        
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // Create a timer that broadcasts odom -> base_link every 100 ms
        timer_ = this->create_wall_timer(
            1s,
            [this]()
            {
                // timer lo
                try
                {
                auto t =
                tf_buffer_->lookupTransform("odom", "laser", tf2::TimePointZero);
                RCLCPP_INFO(this->get_logger(), "Laser at x=%.2f", t.transform.translation.x);

                Eigen::Isometry3d T = tf2::transformToEigen(t);   // 4x4 matrix
                Eigen::Vector3d p_laser(1.0, 0.0, 0.0);           // 1 m in front of laser
                Eigen::Vector3d p_odom = T * p_laser;             // matrix × point
                RCLCPP_INFO(this->get_logger(), "Point in odom: x=%.2f y=%.2f z=%.2f",
                            p_odom.x(), p_odom.y(), p_odom.z());
                }
                catch(const tf2::TransformException & e)
                {
                    RCLCPP_WARN(this->get_logger(), "Failed to lookup transform: %s", e.what());
                }
                
            });
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace my_robot_practice

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_robot_practice::LaserPositionListener)
