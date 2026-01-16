#include "quadruped_leg_controller/leg_controller.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_lifecycle/state.hpp>

namespace leg_controller {

LegController::LegController()
    : natural_frequency_(20.0),
      swing_kp_base_(Eigen::Vector3d(3000.0, 3000.0, 3000.0)),
      swing_kd_base_(Eigen::Vector3d(30.0, 30.0, 30.0)) {}

controller_interface::InterfaceConfiguration
LegController::command_interface_configuration() const {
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
LegController::state_interface_configuration() const {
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

// ===== LIFECYCLE METHODEN =====

controller_interface::CallbackReturn LegController::on_init() {
  try {
    // Initialize leg configurations (Cheetah 3 style)
    legs_.resize(4);

    // Front Left
    legs_[0].name = "fl";
    legs_[0].joint_names = {"fl_abad", "fl_hip", "fl_knee"};
    legs_[0].hip_offset = Eigen::Vector3d(0.3, 0.2, 0.0);
    legs_[0].upper_leg_length = 0.2;
    legs_[0].lower_leg_length = 0.2;
    legs_[0].leg_index = 0;

    // Front Right
    legs_[1].name = "fr";
    legs_[1].joint_names = {"fr_abad", "fr_hip", "fr_knee"};
    legs_[1].hip_offset = Eigen::Vector3d(0.3, -0.2, 0.0);
    legs_[1].upper_leg_length = 0.2;
    legs_[1].lower_leg_length = 0.2;
    legs_[1].leg_index = 1;

    // Rear Left
    legs_[2].name = "rl";
    legs_[2].joint_names = {"rl_abad", "rl_hip", "rl_knee"};
    legs_[2].hip_offset = Eigen::Vector3d(-0.3, 0.2, 0.0);
    legs_[2].upper_leg_length = 0.2;
    legs_[2].lower_leg_length = 0.2;
    legs_[2].leg_index = 2;

    // Rear Right
    legs_[3].name = "rr";
    legs_[3].joint_names = {"rr_abad", "rr_hip", "rr_knee"};
    legs_[3].hip_offset = Eigen::Vector3d(-0.3, -0.2, 0.0);
    legs_[3].upper_leg_length = 0.2;
    legs_[3].lower_leg_length = 0.2;
    legs_[3].leg_index = 3;

  } catch (const std::exception &e) {
    RCLCPP_FATAL(get_node()->get_logger(), "Exception in on_init: %s",
                 e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
LegController::on_configure(const rclcpp_lifecycle::State &) {
  auto node = get_node();

  // ===== PARAMETER DEKLARIEREN =====
  node->declare_parameter("natural_frequency", 20.0);
  node->declare_parameter("front_hip_offset",
                          std::vector<double>{0.3, 0.2, 0.0});
  node->declare_parameter("rear_hip_offset",
                          std::vector<double>{-0.3, 0.2, 0.0});
  node->declare_parameter("upper_leg_length", 0.2);
  node->declare_parameter("lower_leg_length", 0.2);
  node->declare_parameter("hip_to_shoulder_length", 0.2);
  node->declare_parameter("swing_kp",
                          std::vector<double>{3000.0, 3000.0, 3000.0});
  node->declare_parameter("swing_kd", std::vector<double>{30.0, 30.0, 30.0});
  node->declare_parameter("torque_limits",
                          std::vector<double>{250.0, 250.0, 250.0});
  node->declare_parameter(
      "joints.front_left",
      std::vector<std::string>{"fl_abad", "fl_hip", "fl_knee"});
  node->declare_parameter(
      "joints.front_right",
      std::vector<std::string>{"fr_abad", "fr_hip", "fr_knee"});
  node->declare_parameter(
      "joints.rear_left",
      std::vector<std::string>{"rl_abad", "rl_hip", "rl_knee"});
  node->declare_parameter(
      "joints.rear_right",
      std::vector<std::string>{"rr_abad", "rr_hip", "rr_knee"});

  // ===== PARAMETER EINLESEN =====
  natural_frequency_ = node->get_parameter("natural_frequency").as_double();

  // Array Parameter einlesen
  auto front_hip_offset_param =
      node->get_parameter("front_hip_offset").as_double_array();
  auto rear_hip_offset_param =
      node->get_parameter("rear_hip_offset").as_double_array();
  auto swing_kp_param = node->get_parameter("swing_kp").as_double_array();
  auto swing_kd_param = node->get_parameter("swing_kd").as_double_array();

  // In Eigen Vektoren umwandeln
  if (front_hip_offset_param.size() == 3) {
    legs_[0].hip_offset =
        Eigen::Vector3d(front_hip_offset_param[0], front_hip_offset_param[1],
                        front_hip_offset_param[2]);
    legs_[1].hip_offset =
        Eigen::Vector3d(front_hip_offset_param[0],
                        -front_hip_offset_param[1], // Rechts negativer y-Offset
                        front_hip_offset_param[2]);
  }

  if (rear_hip_offset_param.size() == 3) {
    legs_[2].hip_offset =
        Eigen::Vector3d(rear_hip_offset_param[0], rear_hip_offset_param[1],
                        rear_hip_offset_param[2]);
    legs_[3].hip_offset =
        Eigen::Vector3d(rear_hip_offset_param[0],
                        -rear_hip_offset_param[1], // Rechts negativer y-Offset
                        rear_hip_offset_param[2]);
  }

  if (swing_kp_param.size() == 3) {
    swing_kp_base_ = Eigen::Vector3d(swing_kp_param[0], swing_kp_param[1],
                                     swing_kp_param[2]);
  }

  if (swing_kd_param.size() == 3) {
    swing_kd_base_ = Eigen::Vector3d(swing_kd_param[0], swing_kd_param[1],
                                     swing_kd_param[2]);
  }

  // Längen Parameter
  double upper_len = node->get_parameter("upper_leg_length").as_double();
  double lower_len = node->get_parameter("lower_leg_length").as_double();
  double hipt_to_shoulder_len =
      node->get_parameter("hip_to_shoulder_length").as_double();
  for (auto &leg : legs_) {
    leg.upper_leg_length = upper_len;
    leg.lower_leg_length = lower_len;
    leg.hip_to_shoulder_length = hipt_to_shoulder_len;
  }

  const auto assign_joint_names = [this](const std::vector<std::string> &names,
                                         size_t index,
                                         const std::string &param_path) {
    if (names.size() == 3) {
      legs_[index].joint_names = names;
    } else {
      RCLCPP_WARN(get_node()->get_logger(),
                  "Parameter '%s' expected 3 joint names, got %zu. Using "
                  "defaults instead.",
                  param_path.c_str(), names.size());
    }
  };

  assign_joint_names(node->get_parameter("joints.front_left").as_string_array(),
                     0, "joints.front_left");
  assign_joint_names(
      node->get_parameter("joints.front_right").as_string_array(), 1,
      "joints.front_right");
  assign_joint_names(node->get_parameter("joints.rear_left").as_string_array(),
                     2, "joints.rear_left");
  assign_joint_names(node->get_parameter("joints.rear_right").as_string_array(),
                     3, "joints.rear_right");

  // ===== SUBSCRIBER ERSTELLEN =====
  grf_subscriber_ =
      node->create_subscription<quadruped_interfaces::msg::LegForces>(
          "grf_commands", 10,
          std::bind(&LegController::grf_callback, this, std::placeholders::_1));

  mode_subscriber_ =
      node->create_subscription<quadruped_interfaces::msg::LegModes>(
          "leg_mode_commands", 10,
          std::bind(&LegController::mode_callback, this,
                    std::placeholders::_1));

  // NEUER Subscriber für externe Trajektorien
  swing_traj_subscriber_ =
      node->create_subscription<geometry_msgs::msg::PoseArray>(
          "foot_contacts/mpc", 10,
          std::bind(&LegController::swing_traj_callback, this,
                    std::placeholders::_1));

  RCLCPP_INFO(get_node()->get_logger(), "Leg Controller configured");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
LegController::on_activate(const rclcpp_lifecycle::State &) {
  // Initialize interface mappings
  position_interface_map_.clear();
  velocity_interface_map_.clear();
  effort_interface_map_.clear();

  // Map state interfaces
  for (size_t i = 0; i < state_interfaces_.size(); ++i) {
    const auto &interface = state_interfaces_[i];
    std::string name = interface.get_prefix_name();
    std::string interface_type = interface.get_interface_name();

    if (interface_type == hardware_interface::HW_IF_POSITION) {
      position_interface_map_[name] = i;
    } else if (interface_type == hardware_interface::HW_IF_VELOCITY) {
      velocity_interface_map_[name] = i;
    }
  }

  // Map command interfaces
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    const auto &interface = command_interfaces_[i];
    std::string name = interface.get_prefix_name();
    effort_interface_map_[name] = i;
  }

  // Initialize buffers with arrays for 4 legs
  std::array<Eigen::Vector3d, 4> zero_grf = {
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero()};
  std::array<ControlMode, 4> swing_modes = {SWING, SWING, SWING, SWING};
  std::array<Eigen::Vector3d, 4> zero_traj = {
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero()};

  grf_buffer_.initRT(zero_grf);
  mode_buffer_.initRT(swing_modes);
  swing_traj_buffer_.initRT(zero_traj);

  RCLCPP_INFO(get_node()->get_logger(), "Leg Controller activated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
LegController::on_deactivate(const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_node()->get_logger(), "Leg Controller deactivated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type
LegController::update(const rclcpp::Time & /*time*/,
                      const rclcpp::Duration & /*period*/) {
  // Get latest commands from buffers
  auto grf_commands = *grf_buffer_.readFromRT();
  auto leg_modes = *mode_buffer_.readFromRT();

  // Get body rotation (simplified)
  Eigen::Matrix3d R = get_body_rotation_matrix();

  // For each leg
  for (size_t leg_idx = 0; leg_idx < legs_.size(); ++leg_idx) {
    const auto &leg = legs_[leg_idx];
    ControlMode mode = leg_modes[leg_idx];

    // Get current joint positions and velocities
    Eigen::Vector3d joint_positions, joint_velocities;

    for (int i = 0; i < 3; ++i) {
      joint_positions[i] = get_joint_position(leg.joint_names[i]);
      joint_velocities[i] = get_joint_velocity(leg.joint_names[i]);
    }

    Eigen::Vector3d joint_torques;

    if (mode == SWING) {
      // === SWING MODE: Impedance Control ===
      Eigen::Matrix3d J = calculate_jacobian(leg, joint_positions);
      Eigen::Matrix3d Lambda = calculate_effective_mass(leg, J);

      // Get swing reference from external trajectory
      auto external_traj = *swing_traj_buffer_.readFromRT();
      Eigen::Vector3d ref_pos = external_traj[leg_idx];
      Eigen::Vector3d ref_vel =
          Eigen::Vector3d::Zero(); // Keine Geschwindigkeit

      joint_torques = calculate_swing_torque(
          leg, joint_positions, joint_velocities, ref_pos, ref_vel, Lambda);

    } else {
      // === STANCE MODE: Force Control ===
      Eigen::Vector3d grf_force = grf_commands[leg_idx];
      joint_torques =
          calculate_stance_torque(leg, joint_positions, grf_force, R);
    }

    // Apply torques to joints
    for (int i = 0; i < 3; ++i) {
      set_joint_torque(leg.joint_names[i], joint_torques[i]);
    }
  }

  return controller_interface::return_type::OK;
}

// ===== HELPER METHODEN =====

double LegController::get_joint_position(const std::string &joint_name) const {
  auto it = position_interface_map_.find(joint_name);
  if (it != position_interface_map_.end()) {
    auto optional_value = state_interfaces_[it->second].get_optional<double>();
    if (optional_value) {
      return optional_value.value();
    }
  }
  return 0.0;
}

double LegController::get_joint_velocity(const std::string &joint_name) const {
  auto it = velocity_interface_map_.find(joint_name);
  if (it != velocity_interface_map_.end()) {
    auto optional_value = state_interfaces_[it->second].get_optional<double>();
    if (optional_value) {
      return optional_value.value();
    }
  }
  return 0.0;
}

void LegController::set_joint_torque(const std::string &joint_name,
                                     double torque) {
  auto it = effort_interface_map_.find(joint_name);
  if (it != effort_interface_map_.end()) {
    unsigned int max_tries = 10;
    bool success = false;
    for (unsigned int attempt = 0; attempt < max_tries && !success; ++attempt) {
      success = command_interfaces_[it->second].set_value(torque);
    }
    if (!success) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                           1000, "Failed to set torque for joint %s",
                           joint_name.c_str());
    }
  }
}

} // namespace leg_controller

// WICHTIG: PLUGINLIB_EXPORT_CLASS NUR EINMAL HIER!
PLUGINLIB_EXPORT_CLASS(leg_controller::LegController,
                       controller_interface::ControllerInterface)