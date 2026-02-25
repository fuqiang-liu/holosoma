# BXI Inference for Holosoma

## Prerequisites

- `ROS2`
- `bxi_ros2_pkg` installed at `/opt/bxi/bxi_ros2_pkg`
- `Python 3.10`

## Usage

Follow these steps to run inference on Holosoma.

### 1. Launch the Hardware Interface

Open a terminal and source the BXI workspace, then start the hardware node(robot computer):

```bash
sudo su
source /opt/bxi/bxi_ros2_pkg/setup.bash
ros2 launch hardware_elf3 hardware_elf3_launch.py
```

### 2. Run Inference

In a new terminal, source the BXI environment again and execute the policy script. Replace xxx with the actual path to your policy script and any required arguments:

```bash
sudo su
source /opt/bxi/bxi_ros2_pkg/setup.bash
python xxx/run_policy.py -xxx
```
