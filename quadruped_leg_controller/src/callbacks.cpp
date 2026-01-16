#include "quadruped_leg_controller/leg_controller.hpp"
#include <rclcpp_lifecycle/state.hpp>

namespace leg_controller {

void LegController::grf_callback(
    const quadruped_interfaces::msg::LegForces::SharedPtr msg) {
  std::array<Eigen::Vector3d, 4> grf_forces;

  if (msg->forces.size() >= 4) {
    for (int i = 0; i < 4; ++i) {
      grf_forces[i] =
          Eigen::Vector3d(msg->forces[i].force.x, msg->forces[i].force.y,
                          msg->forces[i].force.z);
    }
  } else {
    grf_forces.fill(Eigen::Vector3d::Zero());
  }

  grf_buffer_.writeFromNonRT(grf_forces);
}

void LegController::mode_callback(
    const quadruped_interfaces::msg::LegModes::SharedPtr msg) {
  std::array<ControlMode, 4> modes;

  if (msg->modes.size() >= 4) {
    for (int i = 0; i < 4; ++i) {
      modes[i] = msg->modes[i] ? STANCE : SWING;
    }
  } else {
    modes.fill(SWING);
  }

  mode_buffer_.writeFromNonRT(modes);
}

void LegController::swing_traj_callback(
    const geometry_msgs::msg::PoseArray::SharedPtr msg) {
  std::array<Eigen::Vector3d, 4> positions;

  if (msg->poses.size() >= 4) {
    for (int i = 0; i < 4; ++i) {
      positions[i] =
          Eigen::Vector3d(msg->poses[i].position.x, msg->poses[i].position.y,
                          msg->poses[i].position.z);
    }
  } else {
    positions.fill(Eigen::Vector3d::Zero());
    RCLCPP_WARN(get_node()->get_logger(),
                "Received PoseArray with %zu poses, expected 4",
                msg->poses.size());
  }

  swing_traj_buffer_.writeFromNonRT(positions);
}

} // namespace leg_controller