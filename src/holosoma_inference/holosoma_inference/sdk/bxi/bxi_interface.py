"""BXI ELF3 robot interface using ROS2 (rclpy)."""

from __future__ import annotations

import threading

import numpy as np
from termcolor import colored

from holosoma_inference.config.config_types import RobotConfig
from holosoma_inference.sdk.base.base_interface import BaseInterface

import communication.srv as bxiSrv

class BxiInterface(BaseInterface):
    """
    Interface for BXI ELF3 robots using ROS2 ``communication`` messages.

    Unlike the Unitree (DDS/C++ binding) and Booster (DDS/Python SDK)
    interfaces, BXI uses ROS2 Humble as its middleware:

    * **State reception**: subscribes to ``{topic_prefix}joint_states``
      (``sensor_msgs/JointState``) and ``{topic_prefix}imu_data``
      (``sensor_msgs/Imu``).
    * **Command sending**: publishes ``communication/ActuatorCmds`` on
      ``{topic_prefix}actuators_cmds``.
    * **Joystick**: subscribes to ``motion_commands``
      (``communication/MotionCommands``) for velocity commands from a
      gamepad node.

    The ``topic_prefix`` defaults to ``"hardware/"`` for real robot
    deployment and ``"simulation/"`` for MuJoCo simulation (set via
    ``interface_str`` constructor parameter).
    """

    def __init__(
        self,
        robot_config: RobotConfig,
        domain_id: int = 0,
        interface_str: str | None = None,
        use_joystick: bool = True,
    ):
        super().__init__(robot_config, domain_id, interface_str, use_joystick)

        self._kp_level = 1.0
        self._kd_level = 1.0

        # Default to "hardware/" for real-robot deployment.
        self._topic_prefix = "hardware/" #"simulation/"

        self._init_ros2()

        if use_joystick:
            self._init_joystick()

    # ------------------------------------------------------------------
    # Initialization helpers
    # ------------------------------------------------------------------

    def _init_ros2(self):
        """Boot rclpy (if needed) and create the ROS2 node + components."""
        import rclpy
        from rclpy.executors import MultiThreadedExecutor

        if not rclpy.ok():
            rclpy.init()

        self._ros_node = rclpy.create_node("holosoma_bxi_interface")

        # State processor (subscribers)
        from holosoma_inference.sdk.bxi.bxi_state_processor import BxiStateProcessor

        self.state_processor = BxiStateProcessor(
            self.robot_config,
            self._ros_node,
            topic_prefix=self._topic_prefix,
        )

        # Command sender (publisher)
        from holosoma_inference.sdk.bxi.bxi_command_sender import BxiCommandSender

        self.command_sender = BxiCommandSender(
            self.robot_config,
            self._ros_node,
            topic_prefix=self._topic_prefix,
        )
        
        self._init_robot_rest()

        # Spin the node in a background thread so callbacks are processed
        # while the main thread runs the policy control loop.
        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self._ros_node)
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()
        
        #PD control only
        self.robot_reset(1, True)

        print(colored(f"BXI ROS2 interface initialized (prefix={self._topic_prefix!r})", "green"))

    def _init_robot_rest(self):
        self.rest_srv = self._ros_node.create_client(bxiSrv.RobotReset, self._topic_prefix+'robot_reset')
        
    def robot_reset(self, reset_step, release):
        req = bxiSrv.RobotReset.Request()
        req.reset_step = reset_step
        req.release = release
        req.header.frame_id = "elf3"
    
        while not self.rest_srv.wait_for_service(timeout_sec=1.0):
            print('service not available, waiting again...')
            
        self.rest_srv.call_async(req)

    def _init_joystick(self):
        """Subscribe to BXI ``motion_commands`` topic for gamepad velocity input."""
        self._joy_lx = 0.0
        self._joy_ly = 0.0
        self._joy_rx = 0.0
        self._joy_keys = 0

        try:
            import communication.msg as bxi_msg
            from rclpy.qos import qos_profile_sensor_data

            self._ros_node.create_subscription(
                bxi_msg.MotionCommands,
                "motion_commands",
                self._motion_commands_callback,
                qos_profile_sensor_data,
            )
            print(colored("BXI MotionCommands joystick subscription initialized", "green"))
        except Exception as e:
            print(colored(f"Warning: Failed to subscribe to motion_commands: {e}", "yellow"))

    def _motion_commands_callback(self, msg):
        """Map BXI MotionCommands to the unified joystick interface."""
        # MotionCommands carries vel_des.x / vel_des.y / yawdot_des
        self._joy_ly = getattr(msg.vel_des, "x", 0.0)
        self._joy_lx = getattr(msg.vel_des, "y", 0.0)
        self._joy_rx = getattr(msg, "yawdot_des", 0.0)

    # ------------------------------------------------------------------
    # BaseInterface implementation
    # ------------------------------------------------------------------

    def update_config(self, robot_config: RobotConfig):
        """Update config and propagate to internal components."""
        super().update_config(robot_config)
        self.state_processor.config = robot_config
        self.command_sender.config = robot_config

    def get_low_state(self) -> np.ndarray:
        """Return the latest robot state as a Holosoma-format numpy array."""
        return self.state_processor.get_robot_state_data()

    def send_low_command(
        self,
        cmd_q: np.ndarray,
        cmd_dq: np.ndarray,
        cmd_tau: np.ndarray,
        dof_pos_latest: np.ndarray = None,
        kp_override: np.ndarray = None,
        kd_override: np.ndarray = None,
    ):
        """Publish an ActuatorCmds message to the BXI robot."""
        self.command_sender.send_command(
            cmd_q,
            cmd_dq,
            cmd_tau,
            dof_pos_latest,
            kp_override=kp_override,
            kd_override=kd_override,
        )

    # ------------------------------------------------------------------
    # Joystick
    # ------------------------------------------------------------------

    def get_joystick_msg(self):
        """Return a joystick-compatible object with lx/ly/rx/keys attributes."""
        return self

    def get_joystick_key(self, wc_msg=None):
        """Get current key from joystick message."""
        if wc_msg is None:
            wc_msg = self.get_joystick_msg()
        if wc_msg is None:
            return None
        return self._wc_key_map.get(getattr(wc_msg, "keys", 0), None)

    @property
    def lx(self):
        """Left stick X (lateral)."""
        return self._joy_lx

    @property
    def ly(self):
        """Left stick Y (forward/backward)."""
        return self._joy_ly

    @property
    def rx(self):
        """Right stick X (yaw)."""
        return self._joy_rx

    @property
    def keys(self):
        """Button bitmask (from MotionCommands, limited)."""
        return self._joy_keys

    # ------------------------------------------------------------------
    # Gain management
    # ------------------------------------------------------------------

    @property
    def kp_level(self):
        return self._kp_level

    @kp_level.setter
    def kp_level(self, value):
        self._kp_level = value
        self.command_sender.kp_level = value

    @property
    def kd_level(self):
        return self._kd_level

    @kd_level.setter
    def kd_level(self, value):
        self._kd_level = value
        self.command_sender.kd_level = value

    # ------------------------------------------------------------------
    # Cleanup
    # ------------------------------------------------------------------

    def shutdown(self):
        """Shut down the ROS2 node and executor."""
        self._executor.shutdown()
        self._ros_node.destroy_node()
