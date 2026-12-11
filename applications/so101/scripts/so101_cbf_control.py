#!/usr/bin/env python3
"""Joint-limit and table-clearance CBF safety filter for the SO-101 arm."""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from cbf_safety_filter import CBFSafetyFilter
from so101_common import JOINT_NAMES


class SO101CBFController(Node):
    def __init__(self):
        super().__init__("so101_cbf_controller")
        self.declare_parameter("kp", 2.0)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("safety_margin", 0.02)
        self.declare_parameter("table_clearance_m", 0.02)
        self.declare_parameter("cbf_alpha", 0.5)
        self.declare_parameter("goal", [0.0] * len(JOINT_NAMES))

        self.kp = float(self.get_parameter("kp").value)
        self.rate = max(1e-3, float(self.get_parameter("control_rate").value))
        self.margin = float(self.get_parameter("safety_margin").value)
        self.q_des = np.asarray(self.get_parameter("goal").value, dtype=float)
        if self.q_des.shape != (len(JOINT_NAMES),) or not np.all(np.isfinite(self.q_des)):
            raise ValueError("goal must contain six finite joint positions")

        self.cbf = CBFSafetyFilter(
            table_clearance_m=float(self.get_parameter("table_clearance_m").value),
            joint_margin_rad=self.margin,
            alpha=float(self.get_parameter("cbf_alpha").value),
            max_step_dt_s=1.0 / self.rate,
        )
        self.q = np.zeros(len(JOINT_NAMES))
        self.state_received = False
        self.command_pub = self.create_publisher(
            Float64MultiArray, "/so101/joint_commands", 10
        )
        self.joint_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_callback, 10
        )
        self.timer = self.create_timer(1.0 / self.rate, self._control_step)
        self.get_logger().info("SO-101 table-clearance CBF controller initialized")

    def _joint_callback(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if not all(name in positions for name in JOINT_NAMES):
            return
        q = np.array([positions[name] for name in JOINT_NAMES], dtype=float)
        if not np.all(np.isfinite(q)):
            # Hold off commanding until valid feedback returns; np.clip would
            # otherwise pass NaN straight into the joint command.
            self.state_received = False
            self.get_logger().warning("Ignoring non-finite SO-101 joint state")
            return
        self.q = q
        self.state_received = True

    def _get_cbf(self):
        cbf = getattr(self, "cbf", None)
        if cbf is None:
            cbf = CBFSafetyFilter(
                joint_margin_rad=self.margin,
                max_step_dt_s=1.0 / self.rate,
            )
            self.cbf = cbf
        return cbf

    def _control_step(self):
        if not self.state_received:
            return

        velocity = -self.kp * (self.q - self.q_des)
        target = self.q + velocity / self.rate
        if not np.all(np.isfinite(target)):
            self.get_logger().error("Dropping non-finite SO-101 joint command")
            return
        result = self._get_cbf().filter_command(target, self.q)
        if not np.all(np.isfinite(result.command)):
            self.get_logger().error("Dropping non-finite SO-101 joint command")
            return

        message = Float64MultiArray()
        message.data = result.command.tolist()
        self.command_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = SO101CBFController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        # SIGINT has already shut the context down.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
