#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "my_robot_practice/astar.hpp"

using namespace std::chrono_literals;

class AStarPlanner : public rclcpp::Node
{
public:
  AStarPlanner() : Node("astar_planner")
  {
    grid_ = {
      0,0,0,0,1,0,0,0,
      0,0,0,0,1,0,0,0,
      0,0,0,0,1,0,0,0,
      0,0,0,0,1,0,0,0,
      0,0,0,0,0,0,0,0,
    };
    pub_ = create_publisher<nav_msgs::msg::Path>("/plan", 10);
    timer_ = create_wall_timer(1s, [this]() { publishPath(); });
  }

private:
  void publishPath()
  {
    auto cells = my_robot_practice::astar(grid_, kW, kH, 16, 23);
    if (cells.empty()) {
      RCLCPP_WARN(get_logger(), "No path!");
      return;
    }

    nav_msgs::msg::Path msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();

    for (int idx : cells) {
      geometry_msgs::msg::PoseStamped p;
      p.header = msg.header;

      // TODO 1: idx నుంచి x, y (cell coordinates) తీయి
      int x = idx % kW;
      int y = idx / kW;

      // TODO 2: p.pose.position.x, p.pose.position.y = cell center (meters)
      p.pose.position.x = x * kRes + kRes / 2.0;
      p.pose.position.y = y * kRes + kRes / 2.0;
      p.pose.orientation.w = 1.0;
      path_msg_ = msg;
      msg.poses.push_back(p);
    }

    pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "Published path with %zu poses", msg.poses.size());
  }

  static constexpr int kW = 8;
  static constexpr int kH = 5;
  static constexpr double kRes = 0.1;

  std::vector<int> grid_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  nav_msgs::msg::Path path_msg_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AStarPlanner>());
  rclcpp::shutdown();
  return 0;
}