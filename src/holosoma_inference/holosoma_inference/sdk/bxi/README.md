# BXI Inference for Holosoma

## Prerequisites

- `ROS2`
- `bxi_ros2_pkg` installed at `/opt/bxi/bxi_ros2_pkg`
- `Python 3.10`

## Usage

Follow these steps to run inference on Holosoma.

### 1. Launch the Hardware Interface

Open a terminal and source the BXI ROS2 package, then start the hardware node(robot computer):    
```bash
# git clone https://github.com/bxirobotics/bxi_ros2_pkg.git
# put the directory to /opt/bxi
source /opt/bxi/bxi_ros2_pkg/setup.bash # set up ROS2 work env
ros2 launch hardware_elf3 hardware_elf3_launch.py # run hardware node
```


### 2. Run Inference
2.1 In mujoco simulation
2.1.1 To bring up a Mujoco simulator with Elf3 ready in the env, the launch file is in https://github.com/bxirobotics/bxi_rl_controller_ros2_example/blob/main/src/bxi_example_py_elf3/launch/elf3_dof29_sim.launch.py
```
git clone https://github.com/bxirobotics/bxi_rl_controller_ros2_example.git
colcon build
source path/to/install/setup.bash
ros2 launch bxi_example_py_elf3 elf3_dof29_sim.launch.py
```
2.1.2 A sample inference script is at holosoma/bxi_run_elf3.sh 
Before running it for **simulation only** these two spts in  src/holosoma_inference/holosoma_inference/sdk/bxi/bxi_command_sender.py :
```
        self.kp_level: float = 0.8 # for hardware is 1.0
        self.kd_level: float = 0.2  # for hardware is 1.0
```
and 
```
        # Default to "hardware/" for real-robot deployment.
        #self._topic_prefix = "hardware/" #"simulation/"
        self._topic_prefix = "simulation/" #"hardware/"
```
then run 
```
bxi_run_elf3.sh
```        
Elf3 will be walking slowly in Mujoco.



In a new terminal, source the BXI environment again and execute the policy script. Replace xxx with the actual path to your policy script and any required arguments:

```bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
python xxx/run_policy.py -xxx
```