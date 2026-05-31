#pragma once

#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"
#include <rclcpp/rclcpp.hpp>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <realtime_tools/realtime_buffer.hpp>

// Custom messages
#include <quadruped_interfaces/msg/leg_forces.hpp> 
#include <quadruped_interfaces/msg/leg_modes.hpp>
#include <geometry_msgs/msg/pose_array.hpp>  
#include <trajectory_msgs/msg/multi_dof_joint_trajectory_point.hpp>

#include <Eigen/Dense>
#include <vector>
#include <string>
#include <memory>
#include <unordered_map>
#include <array>

// Forward Declarations
namespace leg_controller {

// Leg configuration structure
struct LegConfig {
  std::string name;
  std::vector<std::string> joint_names;
  Eigen::Vector3d hip_offset;
  double hip_to_shoulder_length;
  double upper_leg_length;
  double lower_leg_length;
  int leg_index;
};

// Main controller class
class LegController : public controller_interface::ControllerInterface {
public:
  LegController();
  
  // Interface methods (from controller_interface)
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // Control mode enum
  enum ControlMode { SWING = 0, STANCE = 1 };

private:
  // ROS2 subscriptions
  rclcpp::Subscription<quadruped_interfaces::msg::LegForces>::SharedPtr grf_subscriber_;
  rclcpp::Subscription<quadruped_interfaces::msg::LegModes>::SharedPtr mode_subscriber_;
  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr swing_traj_subscriber_;
  
  // Realtime buffers
  realtime_tools::RealtimeBuffer<std::array<Eigen::Vector3d, 4>> grf_buffer_;
  realtime_tools::RealtimeBuffer<std::array<ControlMode, 4>> mode_buffer_;
  realtime_tools::RealtimeBuffer<std::array<Eigen::Vector3d, 4>> swing_traj_pos_buffer_;
  realtime_tools::RealtimeBuffer<std::array<Eigen::Vector3d, 4>> swing_traj_vel_buffer_;
  realtime_tools::RealtimeBuffer<std::array<Eigen::Vector3d, 4>> swing_traj_acc_buffer_;
  
  // Controller parameters
  double natural_frequency_;
  Eigen::Vector3d swing_kp_base_;
  Eigen::Vector3d swing_kd_base_;
  
  // Leg configurations
  std::vector<LegConfig> legs_;
  
  // Interface indices
  std::unordered_map<std::string, size_t> position_interface_map_;
  std::unordered_map<std::string, size_t> velocity_interface_map_;
  std::unordered_map<std::string, size_t> effort_interface_map_;
  
  // Forward declarations for methods that will be implemented in other files
  // Kinematics
  Eigen::Matrix3d calculate_jacobian(const LegConfig& leg, const Eigen::Vector3d& joint_positions) const;
  Eigen::Vector3d forward_kinematics(const LegConfig& leg, const Eigen::Vector3d& joint_positions) const;
  
  // Control laws
  Eigen::Vector3d calculate_swing_torque(const LegConfig& leg, 
                                         const Eigen::Vector3d& joint_positions,
                                         const Eigen::Vector3d& joint_velocities,
                                         const Eigen::Vector3d& ref_position,
                                         const Eigen::Vector3d& ref_velocity,
                                         const Eigen::Matrix3d& effective_mass) const;
  Eigen::Vector3d calculate_stance_torque(const LegConfig& leg,
                                          const Eigen::Vector3d& joint_positions,
                                          const Eigen::Vector3d& grf_force,
                                          const Eigen::Matrix3d& body_rotation) const;
  Eigen::Matrix3d calculate_effective_mass(const LegConfig& leg, 
                                           const Eigen::Matrix3d& jacobian) const;
  Eigen::Matrix3d get_body_rotation_matrix() const;
  
  // Callbacks
  void grf_callback(const quadruped_interfaces::msg::LegForces::SharedPtr msg);
  void mode_callback(const quadruped_interfaces::msg::LegModes::SharedPtr msg);
  void swing_traj_callback(const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg);
  
  // Helper methods
  double get_joint_position(const std::string& joint_name) const;
  double get_joint_velocity(const std::string& joint_name) const;
  void set_joint_torque(const std::string& joint_name, double torque);
};

} // namespace leg_controller
