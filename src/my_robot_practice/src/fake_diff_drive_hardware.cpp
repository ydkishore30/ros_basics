#include <vector>
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "algorithm"


namespace my_robot_practice {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class FakeDiffDriveHardware : public hardware_interface::SystemInterface
{
public:
  // 1. URDF చదివాక ఒక్కసారి
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    // TODO: pos_, vel_, cmd_ ని info_.joints.size() size తో, 0.0 values తో resize చెయ్యి
    pos_.resize(info_.joints.size(), 0.0);
    vel_.resize(info_.joints.size(), 0.0);
    cmd_.resize(info_.joints.size(), 0.0);
    return CallbackReturn::SUCCESS;
  }

  // 2. controller కి state pointers ఇవ్వడం
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> s;
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      s.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &pos_[i]);
      // TODO: velocity state interface కూడా (&vel_[i])
      s.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &vel_[i]);

    }
    return s;
  }

  // 3. controller కి command pointers ఇవ్వడం
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    // TODO: పైదాని లాగే, CommandInterface, HW_IF_VELOCITY, &cmd_[i]
    std::vector<hardware_interface::CommandInterface> c;
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      c.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &cmd_[i]);
    }
    return c;
  }

  // 4. Day 13 lifecycle
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    // TODO: cmd_ అన్నీ 0.0 (పాత command తో motor తిరగకూడదు, Day 17!), log, SUCCESS
    std::fill(cmd_.begin(), cmd_.end(), 0.0);
    RCLCPP_INFO(rclcpp::get_logger("FakeDiffDriveHardware"), "FakeDiffDriveHardware activated");
    return CallbackReturn::SUCCESS;
  }

  // 5. ప్రతి loop: hardware → memory
  return_type read(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    // TODO: ప్రతి i కి: vel_[i] = cmd_[i];  pos_[i] += vel_[i] * period.seconds();
    //  pos_[i] = pos_[i]

    for (size_t i = 0; i < info_.joints.size(); ++i) {
      vel_[i] = cmd_[i];
      pos_[i] += vel_[i] * period.seconds();
    }
    
    return return_type::OK;
  }

  // 6. ప్రతి loop: memory → hardware
  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    return return_type::OK;   // fake: నిజమైన motor లేదు
  }

private:
  std::vector<double> pos_, vel_, cmd_;
};

}  // namespace my_robot_practice

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(my_robot_practice::FakeDiffDriveHardware, hardware_interface::SystemInterface)