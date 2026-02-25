"""BXI ELF3 state processor using ROS2 subscriptions."""

from __future__ import annotations

import threading

import numpy as np
from scipy.spatial.transform import Rotation

from holosoma_inference.config.config_types.robot import RobotConfig


class BxiStateProcessor:
    """
    State processor for BXI ELF3 robots.

    Subscribes to ROS2 topics for joint states and IMU data,
    then assembles them into the Holosoma state array format.
    """

    def __init__(self, config: RobotConfig, ros_node, topic_prefix: str = "hardware/"):
        self.config = config
        self.ros_node = ros_node
        self.topic_prefix = topic_prefix
        self.num_dof = config.num_joints

        # State arrays matching Holosoma convention
        # q: [base_pos(3), quat(4), joint_pos(num_dof)]
        self.q = np.zeros(3 + 4 + self.num_dof)
        self.q[3] = 1.0  # w=1 identity quaternion
        # dq: [base_lin_vel(3), base_ang_vel(3), joint_vel(num_dof)]
        self.dq = np.zeros(3 + 3 + self.num_dof)
        # ddq: [base_lin_acc(3), base_ang_acc(3), joint_acc(num_dof)]
        self.ddq = np.zeros(3 + 3 + self.num_dof)
        # tau_est: [base_force(3), base_torque(3), joint_torque(num_dof)]
        self.tau_est = np.zeros(3 + 3 + self.num_dof)

        self.robot_state_data = None
        self._lock = threading.Lock()

        # Build name-to-joint-index lookup from config dof_names
        self._joint_name_to_idx: dict[str, int] = {}
        for idx, name in enumerate(config.dof_names):
            self._joint_name_to_idx[name] = idx

        self._init_subscriptions()
        self._update_robot_state_data()

    def _init_subscriptions(self):
        """Create ROS2 subscriptions for joint state and IMU topics."""
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu, JointState

        self._joint_sub = self.ros_node.create_subscription(
            JointState,
            f"{self.topic_prefix}joint_states",
            self._joint_state_callback,
            qos_profile_sensor_data,
        )
        self._imu_sub = self.ros_node.create_subscription(
            Imu,
            f"{self.topic_prefix}imu_data",
            self._imu_callback,
            qos_profile_sensor_data,
        )

    def _joint_state_callback(self, msg):
        """Handle incoming JointState messages from BXI hardware/sim."""
        with self._lock:
            for i, name in enumerate(msg.name):
                j_idx = self._joint_name_to_idx.get(name)
                if j_idx is None:
                    continue
                if i < len(msg.position):
                    self.q[7 + j_idx] = msg.position[i]
                if i < len(msg.velocity):
                    self.dq[6 + j_idx] = msg.velocity[i]
                if i < len(msg.effort):
                    self.tau_est[6 + j_idx] = msg.effort[i]

            self._update_robot_state_data()

    def _imu_callback(self, msg):
        """Handle incoming IMU messages from BXI hardware/sim."""
        with self._lock:
            # BXI IMU provides quaternion as (x, y, z, w) in ROS convention.
            # Holosoma expects (w, x, y, z).
            orient = msg.orientation
            self.q[0:3] = 0.0  # base position (not available)
            self.q[3] = orient.w
            self.q[4] = orient.x
            self.q[5] = orient.y
            self.q[6] = orient.z

            # Angular velocity
            self.dq[3] = msg.angular_velocity.x
            self.dq[4] = msg.angular_velocity.y
            self.dq[5] = msg.angular_velocity.z

            # Linear acceleration
            self.ddq[0] = msg.linear_acceleration.x
            self.ddq[1] = msg.linear_acceleration.y
            self.ddq[2] = msg.linear_acceleration.z

            self._update_robot_state_data()

    def _update_robot_state_data(self):
        """Assemble q, dq, tau_est, ddq into the Holosoma state array."""
        self.robot_state_data = np.concatenate(
            [self.q, self.dq, self.tau_est, self.ddq],
            dtype=np.float64,
        ).reshape(1, -1)

    def get_robot_state_data(self):
        """Return the latest robot state data array."""
        with self._lock:
            return self.robot_state_data
