#include <gtest/gtest.h>
#include "my_robot_practice/astar.hpp"

using namespace my_robot_practice;

TEST(AStar, AroundWall)
{
  const int W = 8, H = 5;
  std::vector<int> grid = {
    0,0,0,0,1,0,0,0,
    0,0,0,0,1,0,0,0,
    0,0,0,0,1,0,0,0,
    0,0,0,0,1,0,0,0,
    0,0,0,0,0,0,0,0,
  };
  auto path = astar(grid, W, H, 16, 23);
  ASSERT_FALSE(path.empty());
  EXPECT_EQ(path.front(), 16);
  EXPECT_EQ(path.back(), 23);
  EXPECT_EQ(path.size() - 1, 11u);
}

TEST(AStar, NoPath)
{
  const int W = 8, H = 5;
  std::vector<int> grid = {
    0,0,0,0,1,0,0,0,
    0,0,0,0,1,0,0,0,
    0,0,0,0,1,0,0,0,
    0,0,0,0,1,0,0,0,
    0,0,0,0,0,0,0,0,
  };
  grid.at(36) = 1;
  auto path = astar(grid, W, H, 16, 23);
  EXPECT_TRUE(path.empty());
}