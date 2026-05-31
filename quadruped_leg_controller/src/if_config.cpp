#include "quadruped_leg_controller/leg_controller.hpp"

controller_interface::InterfaceConfiguration
leg_controller::LegController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto &leg : legs_) {
    for (const auto &joint_name : leg.joint_names) {
      config.names.push_back(joint_name + "/" +
                             hardware_interface::HW_IF_EFFORT);
    }
  }

  return config;
}

controller_interface::InterfaceConfiguration
leg_controller::LegController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto &leg : legs_) {
    for (const auto &joint_name : leg.joint_names) {
      config.names.push_back(joint_name + "/" +
                             hardware_interface::HW_IF_POSITION);
      config.names.push_back(joint_name + "/" +
                             hardware_interface::HW_IF_VELOCITY);
    }
  }

  return config;
}