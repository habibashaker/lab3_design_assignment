# Lab 3 – Pick-and-Place
 
| Name | ID |
|---|---|
| Habiba Ahmed Mohamed Shaker | 9266 |
| Alaa Hossam Eldin | 9338 |
| Abdelrahman Ahmed Mohamed Eid | 9410 |
 
An action server that moves our 4-DOF arm to a pick pose, closes the gripper,
moves to a drop pose and opens the gripper. It uses our own FK and IK.
 
## Packages
 
| Package | Contents |
|---|---|
| `arm_grip_descr` | URDF of the arm |
| `arm_grip_sim` | Gazebo world, controllers, launch file |
| `pick_place_interface` | `PickAndPlace.action` |
| `pick_place` | `pick_place_server` node |
 
## Build
 
Tested on Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic.
 
```bash
git clone https://github.com/habibashaker/lab3_design_assignment.git
cd lab3_design_assignment
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```
 
## Run
 
```bash
# Terminal 1: simulation
ros2 launch arm_grip_sim arm_grip_sim.launch.py
 
# Terminal 2: action server
ros2 run pick_place pick_place_server
 
# Terminal 3: send a goal
ros2 action send_goal /pick_and_place pick_place_interface/action/PickAndPlace \
"{pick_pose: {position: {x: 0.22, y: 0.0, z: 0.17}, orientation: {w: 1.0}},
  drop_pose: {position: {x: 0.18, y: 0.10, z: 0.15}, orientation: {w: 1.0}}}" \
--feedback
```
 
The feedback shows `status` going 0 → 1 → 2 → 3, and `distance` (in mm) getting smaller
during each move. The result is `success: true`.

**Real servos** (optional, in a 4th terminal):
 
```bash
ros2 run pick_place servo_bridge --ros-args -p serial_port:=/dev/ttyUSB0
```
 
This bridge is the same as in Lab 2. It listens to `/arm_controller/joint_trajectory` and sends
`joint1,joint2` in degrees (90 + rad·180/π, clamped to 0–180) to the ESP32 as the text line
`a1,a2\n` over USB serial at 115200 baud. Servo 1 is on GPIO 18 and servo 2 is on GPIO 19.
We only have two servos, so the gripper moves in simulation only.
 
## State machine
 
| Status | Phase | Action |
|---|---|---|
| 0 | Moving to object | IK on `pick_pose`, wait until the arm arrives |
| 1 | Gripping | Close the gripper |
| 2 | Moving object | IK on `drop_pose`, wait until the arm arrives |
| 3 | Dropping | Open the gripper |
 
The node checks arrival by running FK on `/joint_states` and comparing the result with the target.
If the target is unreachable or the move times out, it aborts with `success: false`.