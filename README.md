# Leg Controller ROS2 Node - README

## What does this node do?

This ROS2 node implements the **leg controller** for a quadruped robot. It can switch between two operating modes:

### 📍 **Position Mode** (Swing Phase)
When the foot is in the air, the controller follows a predefined trajectory.

### 💪 **Force Mode** (Stance Phase)
When the foot is on the ground, it applies calculated ground forces.

## The 2 Key Formulas

### 1. **Swing Leg Control** (Position Mode)
```
τ_i = J_i^T [K_p(p_ref - p_actual) + K_d(v_ref - v_actual)] + τ_ff
```
- `τ_i`: Joint torques for leg i
- `J_i`: Jacobian matrix of the leg
- `K_p`, `K_d`: PD controller gains
- `p_ref`, `v_ref`: Reference position/velocity
- `τ_ff`: Feedforward torque

### 2. **Ground Force Control** (Force Mode)
```
τ_i = J_i^T R_i^T f_i
```
- `f_i`: Ground force vector (computed by MPC)
- `R_i`: Rotation matrix (Body → World coordinates)

## ROS2 Topics

### Inputs (Subscriptions)
- **`/foot_position`**: Foot position for swing phase
- **`/ground_force`**: Ground force for stance phase  
- **`/mode_switch`**: Switch between position/force mode
- **`/joint_states`**: Current joint states

### Outputs (Publications)
- **`/joint_commands`**: Joint torque commands to the motors

## How it works

1. **Check input**: Node receives either position OR force
2. **Select mode**: Mode is set based on the input
3. **Calculate torque**: Using the formula above depending on the mode
4. **Send command**: Joint torques to ROS2 Control Manager

## Quick Test

```bash
# Start node
ros2 run leg_controller leg_controller_node

# Send position
ros2 topic pub /foot_position geometry_msgs/Point "{x: 0.3, y: 0.2, z: -0.4}"

# Send force  
ros2 topic pub /ground_force geometry_msgs/Wrench "{force: {x: 50.0, y: 0.0, z: 200.0}}"

# Switch mode
ros2 topic pub /mode_switch std_msgs/Bool "data: true"  # true = Force mode
```

## Important for Implementation

- **Jacobian matrix J_i** must be correctly computed from leg geometry
- **Rotation matrix R_i** from IMU/orientation data
- **Safety limits** for torques (e.g., max 250 Nm)
- **Frequency**: Controller runs at 1 kHz (as in Cheetah Paper)

