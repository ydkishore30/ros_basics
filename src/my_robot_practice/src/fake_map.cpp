#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

class FakeMap : public rclcpp::Node
{
public:
  FakeMap() : Node("fake_map")
  {
    // Day 8: map ఒక్కసారే వస్తుంది → late joiners కోసం transient local
    auto qos = rclcpp::QoS(1).reliable().transient_local();
    pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", qos);

    const std::vector<int> grid = {
      0,0,0,0,1,0,0,0,
      0,0,0,0,1,0,0,0,
      0,0,0,0,1,0,0,0,
      0,0,0,0,1,0,0,0,
      0,0,0,0,0,0,0,0,
    };

    nav_msgs::msg::OccupancyGrid msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();

    // TODO 1: msg.info నింపు
    //   resolution = 0.1, width = 8, height = 5
    msg.info.resolution = 0.1;
    msg.info.width = 8;
    msg.info.height = 5;
    msg.info.origin.position.x = -1.0;
    msg.info.origin.position.y = -0.5;
    msg.info.origin.orientation.w = 1.0;

    // TODO 2: grid (0/1) → msg.data (0/100)
    //   ప్రతి value కి: 1 అయితే 100, 0 అయితే 0 → msg.data లోకి push_back
    for (size_t i =0; i < grid.size(); ++i) {
        if(grid[i] == 1)
            msg.data.push_back(100);
        else
            msg.data.push_back(0);
    }

    pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "Published map %ux%u", msg.info.width, msg.info.height);
  }

private:
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FakeMap>());
  rclcpp::shutdown();
  return 0;
}