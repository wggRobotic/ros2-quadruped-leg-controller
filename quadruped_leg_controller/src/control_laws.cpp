#include "quadruped_leg_controller/leg_controller.hpp"
#include <cmath>

namespace leg_controller {

Eigen::Vector3d LegController::calculate_swing_torque(
    const LegConfig &leg, const Eigen::Vector3d &joint_positions,
    const Eigen::Vector3d &joint_velocities,
    const Eigen::Vector3d &ref_position, const Eigen::Vector3d &ref_velocity,
    const Eigen::Matrix3d &effective_mass
  ) const {
  Eigen::Matrix3d J = calculate_jacobian(leg, joint_positions);

  Eigen::Vector3d current_position = forward_kinematics(leg, joint_positions);
  Eigen::Vector3d current_velocity = J * joint_velocities;

  Eigen::Vector3d pos_error = ref_position - current_position;
  Eigen::Vector3d vel_error = ref_velocity - current_velocity;

  // Calculate adaptive Kp and Kd
  double omega_rad = natural_frequency_ * 2.0 * M_PI;
  Eigen::Vector3d Kp, Kd;

  for (int i = 0; i < 3; ++i) {
    Kp[i] = omega_rad * omega_rad * effective_mass(i, i);
    Kd[i] = 2.0 * std::sqrt(Kp[i] * effective_mass(i, i));
  }

  // PD control in task space
  Eigen::Vector3d force =
      Kp.asDiagonal() * pos_error + Kd.asDiagonal() * vel_error;

  
  // Convert to joint torques
  Eigen::Vector3d tau = J.transpose() * force;

  return tau;
}

Eigen::Vector3d LegController::calculate_stance_torque(
    const LegConfig &leg, const Eigen::Vector3d &joint_positions,
    const Eigen::Vector3d &grf_force,
    const Eigen::Matrix3d &body_rotation
  ) const {
  Eigen::Matrix3d J = calculate_jacobian(leg, joint_positions);
  Eigen::Vector3d force_body = body_rotation.transpose() * grf_force;
  return J.transpose() * force_body;
}

Eigen::Matrix3d LegController::calculate_effective_mass(
    const LegConfig & /*leg*/, const Eigen::Matrix3d &jacobian
  ) const {
  // Simplified effective mass calculation
  Eigen::Vector3d joint_inertias(0.1, 0.2, 0.1);

  Eigen::Matrix3d M_inv =
      Eigen::Vector3d(1.0 / joint_inertias[0], 1.0 / joint_inertias[1],
                      1.0 / joint_inertias[2])
          .asDiagonal();

  Eigen::Matrix3d J_Minv_JT = jacobian * M_inv * jacobian.transpose();

  if (std::abs(J_Minv_JT.determinant()) > 1e-6) {
    return J_Minv_JT.inverse();
  }

  return Eigen::Matrix3d::Identity();
}

Eigen::Matrix3d LegController::get_body_rotation_matrix() const {
  // Simplified: assume level ground
  return Eigen::Matrix3d::Identity();
}

} // namespace leg_controller