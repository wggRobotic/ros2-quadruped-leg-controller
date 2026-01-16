#include "quadruped_leg_controller/leg_controller.hpp"
#include <Eigen/src/Core/Matrix.h>
#include <cmath>

namespace leg_controller {



Eigen::Matrix3d Rx(double q) {
  double c = std::cos(q);
  double s = std::sin(q);

  Eigen::Matrix3d R;
  R << 1, 0, 0, 0, c, -s, 0, s, c;
  return R;
}

Eigen::Matrix3d Ry(double q) {
  double c = std::cos(q);
  double s = std::sin(q);

  Eigen::Matrix3d R;
  R << c, 0, s, 0, 1, 0, -s, 0, c;
  return R;
}


Eigen::Matrix3d
LegController::calculate_jacobian(const LegConfig &leg,
                                  const Eigen::Vector3d &q) const {
  double q1 = q[0];
  double q2 = q[1];
  double q3 = q[2];

  double l1 = leg.hip_to_shoulder_length;
  double l2 = leg.upper_leg_length;
  double l3 = leg.lower_leg_length;

  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();

  // -------- Joint 0 (Base) --------
  Eigen::Vector3d p0 = p;                        // (0,0,0)
  Eigen::Vector3d w0 = Eigen::Vector3d::UnitX(); // X-Achse
  // -------- Joint 1: ABAD --------
  Eigen::Matrix3d R1 = Rx(q1); // <-- HIER kommt R1 her
  R = R * R1;
  p = p + R * Eigen::Vector3d(0, l1, 0);
  Eigen::Vector3d p1 = p;

  // -------- Joint 2: HIP --------
  Eigen::Matrix3d R2 = Ry(q2); // <-- HIER kommt R2 her
  R = R * R2;

  p = p + R * Eigen::Vector3d(0, 0, -l2);
  Eigen::Vector3d p2 = p;

  // -------- Joint 3: KNEE --------
  Eigen::Matrix3d R3 = Ry(q3); // <-- HIER kommt R3 her
  R = R * R3;

  p = p + R * Eigen::Vector3d(0, 0, -l3);
  Eigen::Vector3d p3 = p; // Fußposition

  // -------- Gelenkachsen im Base-Frame --------
  Eigen::Vector3d w1 = Eigen::Vector3d::UnitX();           // ABAD
  Eigen::Vector3d w2 = R1 * Eigen::Vector3d::UnitY();      // HIP
  Eigen::Vector3d w3 = R1 * R2 * Eigen::Vector3d::UnitY(); // KNEE

  // -------- Jacobian --------
  Eigen::Matrix3d J;
  J.col(0) = w1.cross(p3 - p0);
  J.col(1) = w2.cross(p3 - p1);
  J.col(2) = w3.cross(p3 - p2);

  return J;
}


std::vector<Eigen::Vector3d> fk_3dof(double q1, double q2, double q3, double l1,
                                     double l2, double l3) {
  std::vector<Eigen::Vector3d> joints;

  // Basis
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

  joints.push_back(p);

  // Gelenk 1: Rotation um X, Link in Y-Richtung
  R = R * Rx(q1);
  Eigen::Vector3d t1(0.0, l1, 0.0);
  p = p + R * t1;
  joints.push_back(p);

  // Gelenk 2: Rotation um Y, Link in Z-Richtung
  R = R * Ry(q2);
  Eigen::Vector3d t2(0.0, 0.0, -l2);
  p = p + R * t2;
  joints.push_back(p);

  // Gelenk 3: Rotation um Y, Link in Z-Richtung
  R = R * Ry(q3);
  Eigen::Vector3d t3(0.0, 0.0, -l3);
  p = p + R * t3;
  joints.push_back(p);

  return joints;
}

Eigen::Vector3d
LegController::forward_kinematics(const LegConfig &leg,
                                  const Eigen::Vector3d &q) const {
  double q_abad = q[0];
  double q_hip = q[1];
  double q_knee = q[2];

  double l1 = leg.hip_to_shoulder_length;
  double l2 = leg.upper_leg_length;
  double l3 = leg.lower_leg_length;

  Eigen::Vector3d position;

  if (leg.leg_index % 2) {
    position = fk_3dof(q_abad, q_hip, q_knee, l1, l2, l3).at(2);
  } else {
    position = fk_3dof(q_abad, q_hip, q_knee, -l1, l2, l3).at(2);
  }

  position += leg.hip_offset;
  return position;
}

} // namespace leg_controller