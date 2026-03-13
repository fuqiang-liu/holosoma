# BXI Inference for Holosoma

## Prerequisites

- `ROS2`
- `bxi_ros2_pkg` installed at `/opt/bxi/bxi_ros2_pkg`
- `Python 3.10`
- `bxi_rl_controller_ros2_example`

## Usage

clone and install `bxi_ros2_pkg`
```bash
git clone https://github.com/bxirobotics/bxi_ros2_pkg.git
mkdir /opt/bxi/
sudo cp -R ./bxi_ros2_pkg/ /opt/bxi/
```

clone and build `bxi_rl_controller_ros2_example`
```bash
git clone https://github.com/bxirobotics/bxi_rl_controller_ros2_example.git
cd bxi_rl_controller_ros2_example
bash build.sh
```

clone https://github.com/fuqiang-liu/holosoma.git and install

### 1. Run the Simulation

Open a terminal and source the `bxi_rl_controller_ros2_example`:    
```bash
source path/to/bxi_rl_controller_ros2_example/install/setup.bash
ros2 launch bxi_example_py_elf3 elf3_dof29_sim.launch.py #launch mujoco
```

Open another terminal and run `holosoma`
```bash
cd path/to/holosoma
bash bxi_run_elf3_sim.sh
```

when policy run, you can press reset button in mujoco to reset robot pose.

### 2. Run the hardware(root user only)

Open a terminal and source the `bxi_ros2_pkg`:

```bash
sudo su # switch to root user
source opt/bxi/bxi_ros2_pkg/setup.bash
ros2 launch hardware_elf3 hardware_elf3_launch.py # run hardware node
```

Open another terminal and run `holosoma`
```bash
sudo su # switch to root user
source opt/bxi/bxi_ros2_pkg/setup.bash
cd path/to/holosoma
bash bxi_run_elf3_hw.sh
```
