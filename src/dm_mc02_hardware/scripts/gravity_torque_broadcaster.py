#!/usr/bin/env python3
"""Publish the static gravity torque estimate from ROS joint feedback."""

import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from gravity_model import ARM_JOINTS, GravityModel


class GravityTorqueBroadcaster(Node):
    def __init__(self):
        super().__init__("gravity_torque_broadcaster")
        path = self.declare_parameter("urdf_path", "").value
        opening = self.declare_parameter("gripper_position_m", 0.005).value
        gravity = self.declare_parameter("gravity_m_s2", [0.0, 0.0, -9.81]).value
        timeout = self.declare_parameter("joint_state_timeout_s", 0.1).value
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("joint_state_timeout_s must be positive and finite")
        if not path:
            path = Path(get_package_share_directory("test_robot")) / "urdf/test_robot.urdf"
        self._model = GravityModel(ET.parse(path).getroot(), opening, gravity)
        self._timeout_ns = int(timeout * 1_000_000_000)
        self._last_valid_ns = None
        self._invalid = [float("nan")] * len(ARM_JOINTS)
        self._publisher = self.create_publisher(JointState, "~/gravity_torque", 10)
        self.create_subscription(JointState, "joint_states", self._on_joint_state, qos_profile_sensor_data)
        self.create_timer(min(0.02, timeout), self._check_timeout, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Loaded {path} with joint8 locked at {opening:.6f} m")

    def _on_joint_state(self, state):
        stamp = state.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        stale = stamp_ns > 0 and self.get_clock().now().nanoseconds - stamp_ns > self._timeout_ns
        if stale or len(state.name) != len(state.position):
            self._publish_invalid()
            return
        by_name = dict(zip(state.name, state.position))
        positions = [by_name.get(name, float("nan")) for name in ARM_JOINTS]
        if len(by_name) != len(state.name) or not all(math.isfinite(q) for q in positions):
            self._publish_invalid()
            return

        torque = self._model.compute(positions)
        if not all(math.isfinite(tau) for tau in torque):
            self._publish_invalid()
            return
        self._last_valid_ns = time.monotonic_ns()
        self._publish(stamp, positions, torque)

    def _check_timeout(self):
        if self._last_valid_ns is not None and time.monotonic_ns() - self._last_valid_ns >= self._timeout_ns:
            self._publish_invalid()

    def _publish_invalid(self):
        self._last_valid_ns = None
        self._publish(self.get_clock().now().to_msg(), self._invalid, self._invalid)

    def _publish(self, stamp, positions, torque):
        message = JointState()
        message.header.stamp = stamp
        message.name = list(ARM_JOINTS)
        message.position = positions
        message.effort = torque
        self._publisher.publish(message)


def main():
    rclpy.init()
    try:
        node = GravityTorqueBroadcaster()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
