# lift_slide_msgs

Custom ROS 2 message and service definitions for the lift-slide motor system.

## Messages

### MotorStatus.msg

Consolidated motor status message containing:

- **Motion feedback:** `position_m`, `velocity_mps`, `physical_position_m`
- **CiA402 drive state:** `statusword`, `cia402_state`, `mode_of_operation`, `is_enabled`, `is_fault`, `is_target_reached`, `is_homing`
- **Digital inputs:** `digital_inputs_raw`, `upper_limit_switch`, `home_switch`, `lower_limit_switch`, `limit_switch_valid`
- **Homing state:** `homing_complete`, `homing_state`
- **Profile parameters:** `profile_speed_mps`, `profile_accel_mps2`, `profile_decel_mps2`

## Services

### ManualStep.srv

Request a discrete step move.

- **Request:** `direction` (int8: 1=UP, -1=DOWN), `step_m` (float64), `speed_mps` (float64)
- **Response:** `success` (bool), `message` (string)

### ManualJogStart.srv

Start continuous jog movement.

- **Request:** `direction` (int8: 1=UP, -1=DOWN), `speed_mps` (float64)
- **Response:** `success` (bool), `message` (string)

## Build

```bash
colcon build --packages-select lift_slide_msgs
source install/setup.bash
```

Note: This package must be built before packages that depend on it (lift_slide_driver, lift_slide_panel).

## Prerequisites

- ROS 2 (Humble/Iron)
- rosidl_default_generators
- builtin_interfaces

## License

Apache-2.0
