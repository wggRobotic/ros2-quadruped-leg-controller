#include "quadruped_leg_controller/leg_controller.hpp"
#include <cstddef>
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
    const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg) {
  std::array<Eigen::Vector3d, 4> pos;
  std::array<Eigen::Vector3d, 4> vel;
  std::array<Eigen::Vector3d, 4> acc;

  if(msg->points.size()>=1){
    if(msg->points.size()>1){
      RCLCPP_WARN(this->get_node()->get_logger(),"Received Trajectory with %zu points, expected 1",msg->points.size());
      return;
    }
    // At the moment only the first point will be used.
    for(size_t i = 0; i < 4; ++i){
      pos[i] = Eigen::Vector3d(msg->points[1].transforms[i].translation.x,msg->points[1].transforms[i].translation.y,msg->points[1].transforms[i].translation.z);
      vel[i] = Eigen::Vector3d(msg->points[1].velocities[i].linear.x,msg->points[1].velocities[i].linear.y,msg->points[1].velocities[i].linear.z);
      acc[i] = Eigen::Vector3d(msg->points[1].accelerations[i].linear.x,msg->points[1].accelerations[i].linear.y,msg->points[1].accelerations[i].linear.z);
    }
    swing_traj_pos_buffer_.writeFromNonRT(pos);
    swing_traj_vel_buffer_.writeFromNonRT(vel);
    swing_traj_acc_buffer_.writeFromNonRT(acc);
  }
}

} 