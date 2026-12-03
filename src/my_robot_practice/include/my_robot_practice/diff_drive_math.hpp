#pragma once
#include <cmath>

namespace my_robot_practice {

// ticks → ఆ చక్రం నడిచిన దూరం (m)        [Day 18 నుంచి]
inline double ticksToDistance(long ticks, double ticks_per_rev, double radius)
{
  return static_cast<double>(ticks) / ticks_per_rev * 2.0 * M_PI * radius;
}

// రెండు చక్రాల దూరం → robot వేగం (v, w)   [Day 18 నుంచి]
struct RobotVel { double v; double w; };

inline RobotVel robotVelocity(double d_l, double d_r, double wheel_base, double dt)
{
    double d_center = (d_l + d_r) / 2.0;          // సగటు దూరం       (+, ÷ 2)
    double d_theta  = (d_r - d_l) / wheel_base;   // తిరిగిన angle  (కుడి − ఎడమ, ÷ base)
    double v = d_center / dt;
    double w = d_theta  / dt;
  return {v, w};
}

// robot వేగం → ప్రతి చక్రం rad/s          [Day 21, controller చేసే లెక్క]
struct WheelVel { double left; double right; };

inline WheelVel wheelSpeeds(double v, double w, double wheel_base, double radius)
{
  // TODO: left = (v − w·base/2)/radius,  right = (v + w·base/2)/radius
  double left = (v - w * wheel_base / 2.0) / radius;
  double right = (v + w * wheel_base / 2.0) / radius;
  return {left, right};
}

}  // namespace my_robot_practice