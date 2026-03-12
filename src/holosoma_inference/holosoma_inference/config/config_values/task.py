"""Default task configurations for holosoma_inference."""

from __future__ import annotations

from holosoma_inference.config.config_types.task import TaskConfig
import numpy as np

# Locomotion task
locomotion = TaskConfig(
    model_path="",  # Must be provided by user
    rl_rate=50,
    policy_action_scale=0.25,
    use_phase=True,
    gait_period=1.0,
    desired_base_height=0.75,
    residual_upper_body_action=False,
    domain_id=0,
    interface="lo",
    use_joystick=False,
    joystick_type="xbox",
    joystick_device=0,
    use_ros=False,
    wandb_download_dir="/tmp",
)

elf3_locomotion_hw = TaskConfig(
    model_path="",  # Must be provided by user
    rl_rate=50,
    # policy_action_scale=np.array([
    #     0.20747244778427484, 0.15368329465501843, 0.21255949691627476,
    #     0.21255949691627476, 0.21255949691627476, 0.20747244778427484, 0.21255949691627476, 0.29856655262683107, 0.375,
    #     0.21255949691627476, 0.21255949691627476, 0.20747244778427484, 0.21255949691627476, 0.29856655262683107, 0.375,
    #     0.20747244778427484, 0.20747244778427484, 0.3134948802581726, 0.20747244778427484,
    #     0.3134948802581726, 0.3134948802581726, 0.3134948802581726,
    #     0.20747244778427484, 0.20747244778427484, 0.3134948802581726, 0.20747244778427484,
    #     0.3134948802581726, 0.3134948802581726, 0.3134948802581726]),
    policy_action_scale = 0.25, #TODO fix
    use_phase=False,
    gait_period=1.0,
    desired_base_height=0.75,
    residual_upper_body_action=False,
    domain_id=0,
    interface="hardware/",
    use_joystick=False,
    joystick_type="xbox",
    joystick_device=0,
    use_ros=False,
    wandb_download_dir="/tmp",
)

elf3_locomotion_sim = TaskConfig(
    model_path="",  # Must be provided by user
    rl_rate=50,
    # policy_action_scale=np.array([
    #     0.20747244778427484, 0.15368329465501843, 0.21255949691627476,
    #     0.21255949691627476, 0.21255949691627476, 0.20747244778427484, 0.21255949691627476, 0.29856655262683107, 0.375,
    #     0.21255949691627476, 0.21255949691627476, 0.20747244778427484, 0.21255949691627476, 0.29856655262683107, 0.375,
    #     0.20747244778427484, 0.20747244778427484, 0.3134948802581726, 0.20747244778427484,
    #     0.3134948802581726, 0.3134948802581726, 0.3134948802581726,
    #     0.20747244778427484, 0.20747244778427484, 0.3134948802581726, 0.20747244778427484,
    #     0.3134948802581726, 0.3134948802581726, 0.3134948802581726]),
    policy_action_scale = 0.25, #TODO fix
    use_phase=False,
    gait_period=1.0,
    desired_base_height=0.75,
    residual_upper_body_action=False,
    domain_id=0,
    interface="simulation/",
    use_joystick=False,
    joystick_type="xbox",
    joystick_device=0,
    use_ros=False,
    wandb_download_dir="/tmp",
)

# Whole-body tracking task
wbt = TaskConfig(
    model_path="",  # Must be provided by user
    rl_rate=50,
    policy_action_scale=1.0,
    use_phase=False,
    gait_period=1.0,
    desired_base_height=0.75,
    residual_upper_body_action=False,
    domain_id=0,
    interface="lo",
    use_joystick=False,
    joystick_type="xbox",
    joystick_device=0,
    use_ros=False,
    wandb_download_dir="/tmp",
)

DEFAULTS = {
    "locomotion": locomotion,
    "elf3_locomotion_hw": elf3_locomotion_hw,
    "elf3_locomotion_sim": elf3_locomotion_sim,
    "wbt": wbt,
}
