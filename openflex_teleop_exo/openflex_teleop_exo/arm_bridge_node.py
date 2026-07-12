#!/usr/bin/env python3
import select
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Empty, Float64MultiArray


class SCurvePositionProfile:
    """S-curve position trajectory generator with zero start/end velocity and
    acceleration.

    Uses a quintic (5th-order) smoothstep polynomial that guarantees:

    - p(0) = 0,  p'(0) = 0,  p''(0) = 0   (smooth start)
    - p(1) = 1,  p'(1) = 0,  p''(1) = 0   (smooth end)
    - continuous jerk throughout

    Compared to linear interpolation, this eliminates the instantaneous
    velocity jumps at t=0 and t=duration that cause mechanical shock.
    """

    def __init__(self, start_positions, target_positions, duration):
        self.start = np.array(start_positions, dtype=float)
        self.target = np.array(target_positions, dtype=float)
        self.duration = max(float(duration), 0.01)

    def get_position(self, elapsed):
        """Return the S-curve-smoothed position at *elapsed* seconds."""
        if elapsed <= 0.0:
            return self.start.copy()
        if elapsed >= self.duration:
            return self.target.copy()
        t = elapsed / self.duration
        # quintic smoothstep: s(t)=6t⁵-15t⁴+10t³
        s = t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
        return self.start + (self.target - self.start) * s


class OpenFlexArmBridgeNode(Node):
    LEFT_JOINT_NAMES = [f'openarmx_left_joint{i}' for i in range(1, 8)]
    RIGHT_JOINT_NAMES = [f'openarmx_right_joint{i}' for i in range(1, 8)]

    def __init__(self):
        super().__init__('openflex_arm_bridge_node')
        self.declare_parameter('max_joint_diff_rad', 0.873)
        self.declare_parameter('interpolation_duration', 3.0)
        self.declare_parameter('min_interpolation_duration', 0.2)
        self.declare_parameter('interpolation_speed_rad_s', 0.3)
        self.declare_parameter('interpolation_rate_hz', 50.0)
        self.declare_parameter('enable_safety_check', True)
        self.declare_parameter('gripper_scaling_factor', 0.02)
        self.declare_parameter('interpolation_type', 'scurve')
        self.declare_parameter('reset_button_index', 4)
        self.declare_parameter('buttons_active_low', True)
        self.declare_parameter('reset_topic', '~/reset')
        self.declare_parameter('enable_keyboard_reset', False)
        self.declare_parameter('keyboard_reset_key', 'r')

        self.max_joint_diff = float(self.get_parameter('max_joint_diff_rad').value)
        self.max_interpolation_duration = float(self.get_parameter('interpolation_duration').value)
        self.min_interpolation_duration = float(self.get_parameter('min_interpolation_duration').value)
        self.interpolation_speed = float(self.get_parameter('interpolation_speed_rad_s').value)
        self.interpolation_rate = float(self.get_parameter('interpolation_rate_hz').value)
        self.enable_safety_check = bool(self.get_parameter('enable_safety_check').value)
        self.gripper_scale = float(self.get_parameter('gripper_scaling_factor').value)
        self.interpolation_type = self.get_parameter('interpolation_type').value.strip().lower()
        self.reset_button_index = int(self.get_parameter('reset_button_index').value)
        self.buttons_active_low = bool(self.get_parameter('buttons_active_low').value)
        reset_topic = self.get_parameter('reset_topic').value
        self.enable_keyboard_reset = bool(self.get_parameter('enable_keyboard_reset').value)
        self.keyboard_reset_key = self.get_parameter('keyboard_reset_key').value

        self.left_current = None
        self.right_current = None
        self.left_target = None
        self.right_target = None
        self.left_interp = False
        self.right_interp = False
        self.left_interp_profile = None
        self.right_interp_profile = None
        self.left_interp_start = None
        self.right_interp_start = None
        self.left_interp_target = None
        self.right_interp_target = None
        self.left_interp_time = None
        self.right_interp_time = None
        self.left_interp_duration = self.max_interpolation_duration
        self.right_interp_duration = self.max_interpolation_duration
        self.left_ready = False
        self.right_ready = False
        self.left_first_command = True
        self.right_first_command = True
        self.left_no_state_warned = False
        self.right_no_state_warned = False
        self.left_gripper_target = 0.0
        self.right_gripper_target = 0.0
        self.left_current_cmd = None
        self.right_current_cmd = None
        self.reset_requested = False
        self.reset_pressed_last = False
        self.reset_skip_safety_count = 0

        self.left_sub = self.create_subscription(JointState, '/left_arm/joint_command', self._left_cb, 10)
        self.right_sub = self.create_subscription(JointState, '/right_arm/joint_command', self._right_cb, 10)
        self.joint_states_sub = self.create_subscription(JointState, '/joint_states', self._joint_states_cb, 10)
        self.gamepad_sub = self.create_subscription(Joy, '/exo/gamepad_keys', self._gamepad_cb, 10)
        self.reset_sub = self.create_subscription(Empty, reset_topic, self._reset_topic_cb, 10)

        # Optional keyboard reset listener (non-blocking stdin poll).
        self._old_term_settings = None
        if self.enable_keyboard_reset:
            try:
                import termios
                import tty
                self._old_term_settings = termios.tcgetattr(sys.stdin)
                tty.setcbreak(sys.stdin.fileno())
                self.get_logger().info(
                    f'Keyboard reset enabled — press {self.keyboard_reset_key!r} to re-anchor arms')
            except Exception as exc:
                self.get_logger().warn(f'Cannot set up keyboard reset: {exc}')

        self.left_pub = self.create_publisher(Float64MultiArray, '/left_forward_position_controller/commands', 10)
        self.right_pub = self.create_publisher(Float64MultiArray, '/right_forward_position_controller/commands', 10)

        self.timer = self.create_timer(1.0 / self.interpolation_rate, self._tick)
        self.get_logger().info(
            f'OpenFlex arm bridge started, safety={self.enable_safety_check}, '
            f'max_diff={self.max_joint_diff:.3f} rad, '
            f'duration={self.min_interpolation_duration:.2f}–{self.max_interpolation_duration:.1f}s '
            f'(adaptive, speed={self.interpolation_speed:.2f} rad/s), '
            f'interpolation={self.interpolation_type}, '
            f'reset_button=buttons[{self.reset_button_index}], '
            f'gripper_scale={self.gripper_scale:.4f}'
        )

    def _joint_states_cb(self, msg: JointState):
        left = []
        right = []
        for i in range(1, 8):
            name = f'openarmx_left_joint{i}'
            if name in msg.name:
                left.append(msg.position[msg.name.index(name)])
        for i in range(1, 8):
            name = f'openarmx_right_joint{i}'
            if name in msg.name:
                right.append(msg.position[msg.name.index(name)])
        if len(left) == 7:
            self.left_current = np.array(left)
            self.left_ready = True
        if len(right) == 7:
            self.right_current = np.array(right)
            self.right_ready = True

    def _left_cb(self, msg: JointState):
        self._process('left', msg)

    def _right_cb(self, msg: JointState):
        self._process('right', msg)

    def _gamepad_cb(self, msg: Joy):
        """Detect rising edge of the reset button to trigger pose re-anchoring."""
        if len(msg.buttons) <= self.reset_button_index:
            return
        raw = int(msg.buttons[self.reset_button_index])
        pressed = (raw == 0) if self.buttons_active_low else (raw != 0)
        if pressed and not self.reset_pressed_last:
            self.reset_requested = True
            self.get_logger().info(
                f'Reset button pressed (buttons[{self.reset_button_index}]) — '
                f'will re-anchor arms to current EXO pose'
            )
        self.reset_pressed_last = pressed

    def _reset_topic_cb(self, msg: Empty):
        """Topic-based reset trigger — any publisher can request re-anchoring."""
        self.reset_requested = True
        self.get_logger().info('Reset requested via topic — will re-anchor arms')

    def _compute_interpolation_duration(self, target, current):
        """Return an adaptive duration so every joint moves at or below
        ``interpolation_speed`` rad/s."""
        max_diff = float(np.max(np.abs(np.array(target, dtype=float)
                                       - np.array(current, dtype=float))))
        duration = max_diff / max(self.interpolation_speed, 0.01)
        return float(np.clip(duration, self.min_interpolation_duration,
                             self.max_interpolation_duration))

    def _process(self, side: str, msg: JointState):
        if len(msg.position) < 7:
            return
        target = np.array(msg.position[:7], dtype=float)
        gripper = float(msg.position[7]) if len(msg.position) >= 8 else 0.0
        current = self.left_current if side == 'left' else self.right_current
        if current is None:
            if side == 'left' and not self.left_no_state_warned:
                self.get_logger().warn('[LEFT] waiting for /joint_states before forwarding arm commands')
                self.left_no_state_warned = True
            elif side == 'right' and not self.right_no_state_warned:
                self.get_logger().warn('[RIGHT] waiting for /joint_states before forwarding arm commands')
                self.right_no_state_warned = True
            return

        first = (side == 'left' and self.left_first_command) or (side == 'right' and self.right_first_command)
        if side == 'left':
            self.left_first_command = False
        else:
            self.right_first_command = False

        if first:
            do_safety_check = self.enable_safety_check and self.reset_skip_safety_count <= 0
            if self.reset_skip_safety_count > 0:
                self.reset_skip_safety_count -= 1
                self.get_logger().info(
                    f'[{side.upper()}] safety check skipped for reset-triggered interpolation'
                )
            if do_safety_check:
                diffs = np.abs(target - current)
                max_diff = float(np.max(diffs))
                if max_diff > self.max_joint_diff:
                    self._log_safety_failure(side, current, target, diffs)
                    raise SystemExit('safety check failed')
            if side == 'left':
                self.left_interp = True
                self.left_interp_start = current.copy()
                self.left_interp_target = target.copy()
                self.left_interp_time = time.time()
                self.left_interp_duration = self._compute_interpolation_duration(target, current)
                self.left_gripper_target = gripper
                if self.interpolation_type == 'scurve':
                    self.left_interp_profile = SCurvePositionProfile(
                        current, target, self.left_interp_duration)
                else:
                    self.left_interp_profile = None
            else:
                self.right_interp = True
                self.right_interp_start = current.copy()
                self.right_interp_target = target.copy()
                self.right_interp_time = time.time()
                self.right_interp_duration = self._compute_interpolation_duration(target, current)
                self.right_gripper_target = gripper
                if self.interpolation_type == 'scurve':
                    self.right_interp_profile = SCurvePositionProfile(
                        current, target, self.right_interp_duration)
                else:
                    self.right_interp_profile = None
        elif side == 'left':
            self.left_target = target
            self.left_gripper_target = gripper
            if self.left_interp:
                # Re-anchor interpolation from current interpolated position to new target
                cur_cmd = self.left_current_cmd if self.left_current_cmd is not None else current
                self.left_interp_start = cur_cmd.copy()
                self.left_interp_target = target.copy()
                self.left_interp_time = time.time()
                self.left_interp_duration = self._compute_interpolation_duration(target, cur_cmd)
                if self.interpolation_type == 'scurve':
                    self.left_interp_profile = SCurvePositionProfile(
                        self.left_interp_start, self.left_interp_target, self.left_interp_duration)
            else:
                self._publish(side, target, gripper)
        else:
            self.right_target = target
            self.right_gripper_target = gripper
            if self.right_interp:
                # Re-anchor interpolation from current interpolated position to new target
                cur_cmd = self.right_current_cmd if self.right_current_cmd is not None else current
                self.right_interp_start = cur_cmd.copy()
                self.right_interp_target = target.copy()
                self.right_interp_time = time.time()
                self.right_interp_duration = self._compute_interpolation_duration(target, cur_cmd)
                if self.interpolation_type == 'scurve':
                    self.right_interp_profile = SCurvePositionProfile(
                        self.right_interp_start, self.right_interp_target, self.right_interp_duration)
            else:
                self._publish(side, target, gripper)

    def _tick(self):
        # --- keyboard reset (non-blocking stdin poll) ---
        if self.enable_keyboard_reset and select.select([sys.stdin], [], [], 0)[0]:
            try:
                ch = sys.stdin.read(1)
                if ch == self.keyboard_reset_key:
                    self.reset_requested = True
                    self.get_logger().info(
                        f'Keyboard reset triggered (key={self.keyboard_reset_key!r}) — '
                        f'will re-anchor arms')
            except Exception:
                pass  # ignore transient read errors

        if self.reset_requested:
            self.left_interp = False
            self.right_interp = False
            self.left_interp_profile = None
            self.right_interp_profile = None
            self.left_first_command = True
            self.right_first_command = True
            self.reset_skip_safety_count = 2
            self.reset_requested = False
            self.get_logger().info(
                'Reset: cancelled ongoing interpolation, '
                'waiting for next EXO data to re-anchor'
            )

        now = time.time()
        if self.left_interp:
            elapsed = now - self.left_interp_time
            if self.left_interp_profile is not None:
                cmd = self.left_interp_profile.get_position(elapsed)
                done = elapsed >= self.left_interp_profile.duration
            else:
                p = min(elapsed / self.left_interp_duration, 1.0)
                cmd = self.left_interp_start + (self.left_interp_target - self.left_interp_start) * p
                done = p >= 1.0
            self.left_current_cmd = cmd.copy()
            self._publish('left', cmd, self.left_gripper_target)
            if done:
                self.left_interp = False
                self.left_interp_profile = None
        if self.right_interp:
            elapsed = now - self.right_interp_time
            if self.right_interp_profile is not None:
                cmd = self.right_interp_profile.get_position(elapsed)
                done = elapsed >= self.right_interp_profile.duration
            else:
                p = min(elapsed / self.right_interp_duration, 1.0)
                cmd = self.right_interp_start + (self.right_interp_target - self.right_interp_start) * p
                done = p >= 1.0
            self.right_current_cmd = cmd.copy()
            self._publish('right', cmd, self.right_gripper_target)
            if done:
                self.right_interp = False
                self.right_interp_profile = None

    def _log_safety_failure(self, side: str, current, target, diffs):
        names = self.LEFT_JOINT_NAMES if side == 'left' else self.RIGHT_JOINT_NAMES
        max_idx = int(np.argmax(diffs))
        lines = [
            f'[{side}] safety check failed: max joint diff '
            f'{diffs[max_idx]:.3f} rad ({np.rad2deg(diffs[max_idx]):.1f} deg) '
            f'on {names[max_idx]}, threshold={self.max_joint_diff:.3f} rad '
            f'({np.rad2deg(self.max_joint_diff):.1f} deg)',
            f'[{side}] current(deg): {np.rad2deg(current).round(1).tolist()}',
            f'[{side}] target(deg):  {np.rad2deg(target).round(1).tolist()}',
            f'[{side}] diff(deg):    {np.rad2deg(diffs).round(1).tolist()}',
        ]
        for i, name in enumerate(names):
            lines.append(
                f'[{side}] {name}: current={current[i]: .4f} rad '
                f'({np.rad2deg(current[i]): .1f} deg), target={target[i]: .4f} rad '
                f'({np.rad2deg(target[i]): .1f} deg), diff={diffs[i]: .4f} rad '
                f'({np.rad2deg(diffs[i]): .1f} deg)'
            )
        self.get_logger().error('\n' + '\n'.join(lines))

    def _publish(self, side: str, joint_positions, gripper: float):
        msg = Float64MultiArray()
        msg.data = list(joint_positions) + [float(gripper) * self.gripper_scale]
        if side == 'left':
            self.left_pub.publish(msg)
        else:
            self.right_pub.publish(msg)

    def destroy_node(self):
        """Restore terminal settings before shutdown."""
        if self._old_term_settings is not None:
            try:
                import termios
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old_term_settings)
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OpenFlexArmBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
