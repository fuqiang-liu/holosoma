"""BXI ELF3 command sender using ROS2 ActuatorCmds publisher."""

from __future__ import annotations

import numpy as np

from holosoma_inference.config.config_types.robot import RobotConfig


class BxiCommandSender:
    """
    Command sender for BXI ELF3 robots.

    Publishes ``communication.msg.ActuatorCmds`` messages on the
    ``{topic_prefix}actuators_cmds`` ROS2 topic. Each message carries
    per-joint position, velocity, torque, kp, and kd arrays — the BXI
    motor controller runs a PD loop on the robot side:

        tau = kp * (q_target - q) + kd * (dq_target - dq) + tau_ff
    """

    def __init__(self, config: RobotConfig, ros_node, topic_prefix: str = "hardware/"):
        self.config = config
        self.ros_node = ros_node
        self.topic_prefix = topic_prefix

        self.kp_level: float = 1.0
        self.kd_level: float = 1.0

        self._init_publisher()

    def _init_publisher(self):
        """Create the ROS2 publisher for ActuatorCmds."""
        import communication.msg as bxi_msg

        self._ActuatorCmds = bxi_msg.ActuatorCmds
        self._publisher = self.ros_node.create_publisher(
            bxi_msg.ActuatorCmds,
            f"{self.topic_prefix}actuators_cmds",
            10,
        )

    def send_command(
        self,
        cmd_q: np.ndarray,
        cmd_dq: np.ndarray,
        cmd_tau: np.ndarray,
        dof_pos_latest: np.ndarray = None,
        kp_override: np.ndarray = None,
        kd_override: np.ndarray = None,
    ):
        """
        Build and publish an ActuatorCmds message.

        Args:
            cmd_q: target joint positions (num_joints,)
            cmd_dq: target joint velocities (num_joints,)
            cmd_tau: feedforward torques (num_joints,)
            dof_pos_latest: unused, kept for interface compatibility
            kp_override: optional per-joint KP override (num_joints,)
            kd_override: optional per-joint KD override (num_joints,)
        """
        num_joints = self.config.num_joints

        # Resolve per-joint gains
        if kp_override is not None:
            kp = np.asarray(kp_override, dtype=np.float64)
        elif self.config.motor_kp is not None:
            kp = np.array(self.config.motor_kp, dtype=np.float64)
        else:
            kp = np.zeros(num_joints)

        if kd_override is not None:
            kd = np.asarray(kd_override, dtype=np.float64)
        elif self.config.motor_kd is not None:
            kd = np.array(self.config.motor_kd, dtype=np.float64)
        else:
            kd = np.zeros(num_joints)

        # Apply runtime gain scaling
        kp = kp * self.kp_level
        kd = kd * self.kd_level

        # Build the ActuatorCmds message
        msg = self._ActuatorCmds()
        msg.header.stamp = self.ros_node.get_clock().now().to_msg()
        msg.header.frame_id = self.config.robot  # e.g. "elf3"

        # Joint names in config order — BXI expects the name list to
        # tell the motor controller which actuator each slot addresses.
        msg.actuators_name = list(self.config.dof_names)

        # Position / velocity / torque targets
        msg.pos = [float(cmd_q[j]) for j in range(num_joints)]
        msg.vel = [float(cmd_dq[j]) for j in range(num_joints)]
        msg.torque = [float(cmd_tau[j]) for j in range(num_joints)]

        # PD gains
        msg.kp = [float(kp[j]) for j in range(num_joints)]
        msg.kd = [float(kd[j]) for j in range(num_joints)]

        self._publisher.publish(msg)
