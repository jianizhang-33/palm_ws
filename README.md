# palm_ur_teleop

Moving a UR10e robot in simulation with my hand, using a normal webcam and ROS 2 Humble.

## 1. Idea

<p align="center"><img src="docs/idea_sketch.jpg" alt="idea sketch" width="50%"></p>

Hand 1: when my palm is open and I move it left, right, up or down, the TCP of the robot follows it in the XY plane.

Hand 2: when I make a fist, the robot stops moving in XY. Moving the fist up and down moves the TCP along Z.

If my hand leaves the camera image, the robot stays where it is. When the hand comes back, it continues from there (like picking up a mouse and putting it down again).

### How it works

<p align="center"><img src="docs/architecture.jpg" alt="system architecture" width="50%"></p>

WSL2 cannot open the webcam, so a small script on Windows reads it and streams the images over HTTP. Everything else runs in ROS 2 Humble inside a Docker container.

| Package | What it does | Input | Output |
|---|---|---|---|
| `palm_detector` | Finds the hand with MediaPipe and decides if it is open or a fist | webcam stream from `camera_server.py` | `/palm/state`, `/palm/position`, `/palm/debug_image` |
| `palm_teleop` | Makes the TCP follow the hand: compares the hand with where it started and sends a velocity to Servo | `/palm/state`, `/palm/position`, TCP pose from TF | `/servo_node/delta_twist_cmds` |

## 2. Simulation

<!-- Put the video here. Easiest way: edit this file on github.com and drag the .mp4 into the editor. GitHub uploads it and pastes a link that plays as a video. -->
https://github.com/user-attachments/assets/f10882ec-7422-4a29-b055-a0a7a0ca147c
<img width="800" height="480" alt="01" src="https://github.com/user-attachments/assets/ee4a8497-870a-470a-8eb2-f25bb5250f01" />


<img width="800" height="480" alt="02" src="https://github.com/user-attachments/assets/fa55cb86-1875-422c-b853-0ab1a5bb8092" />
https://github.com/user-attachments/assets/96a834da-5ffd-4e72-9d2e-cb0be9f48b8b

## 3. How to use it

### What you need

- A webcam
- ROS 2 Humble on Ubuntu 22.04. I used WSL2 on Windows with a Docker container.

**Option A: same IAAC course.** Use the course container, it already has ROS 2 Humble, the UR driver and MoveIt:

```bash
git clone -b vision https://github.com/HuanyuL/deco2_robotic_mosaic.git
cd deco2_robotic_mosaic
.docker/build_image.sh
.docker/run_user.sh
```

`run_user.sh` creates a new container every time. Next time, use `docker start <container name>` instead.

**Option B: your own ROS 2 Humble.** Install the UR driver, MoveIt and MoveIt Servo:

```bash
sudo apt install ros-humble-ur ros-humble-moveit ros-humble-moveit-servo
```

**For both:** install MediaPipe (inside the container for option A):

```bash
python3 -m pip install --user mediapipe "numpy<2"
```

The first time `palm_detector` runs, it downloads the MediaPipe hand model (a few MB) to `~/.cache/palm_detector/`.

### Build

Clone this repo into your home folder

### Run

You need three terminals.

**1. Camera.** The detector reads the webcam as a stream from `tools/camera_server.py`. Run it on the computer that has the webcam. If you use WSL like me, run it on Windows, because WSL cannot open the webcam directly.

```bash
pip install opencv-python
python tools/camera_server.py
```

Open http://127.0.0.1:8080 in a browser to check that you see the image.

**2. Robot simulation** (UR10e with fake hardware, MoveIt, Servo and RViz).

Option A, in the course container (this is what I used):

```bash
source /dev_ws/install/setup.bash
ros2 launch ur_commander iaac_ur10e.launch.py sim:=true \
    initial_joint_controller:=forward_position_controller launch_servo:=true
```

Option B, with the standard UR packages (the same thing in two commands, but I did not test it this way). With fake hardware the `robot_ip` can be anything:

```bash
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur10e robot_ip:=yyy.yyy.yyy.yyy \
    use_fake_hardware:=true launch_rviz:=false initial_joint_controller:=forward_position_controller
```

```bash
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur10e launch_rviz:=true launch_servo:=true
```

**3. Hand control:**

```bash
cd ~/palm_ws
source install/setup.bash
ros2 launch palm_teleop palm_control.launch.py
```

At the start the robot jumps to a ready pose, because the default pose (arm straight up) is a singularity and Servo refuses to move there. Wait for `Hand control is ON.`, then show your hand to the camera.

To go back to the ready pose:

```bash
ros2 service call /palm_teleop/go_ready std_srvs/srv/Trigger
```

The jump to the ready pose only makes sense in simulation. Do not use it on a real robot (`go_ready_on_start:=false`).

### Settings

If a direction feels wrong, or the robot moves too little or too much, change it when launching, for example:

```bash
ros2 launch palm_teleop palm_control.launch.py invert_y:=true scale_xy:=0.8
```

- `scale_xy`: how far the TCP moves when the hand crosses the whole image (default 0.5 m)
- `scale_z`: the same for the fist and Z (default 0.4 m)
- `invert_x`, `invert_y`, `invert_z`, `swap_xy`: flip or swap directions
- `max_linear_speed`, `max_z_speed`: speed limits (default 0.10 and 0.08 m/s)

### Topics

- `/palm/state` (Int32): 0 no hand, 1 open palm, 2 fist
- `/palm/position` (PointStamped): palm centre in the image, 0 to 1
- `/palm/debug_image` (Image): camera image with the hand drawn on it, you can show it in RViz
- `/servo_node/delta_twist_cmds` (TwistStamped): what `palm_teleop` sends to Servo

### Files

| File | What it is for |
|---|---|
| `tools/camera_server.py` | Runs on Windows. Reads the webcam and streams it on port 8080 |
| `src/palm_detector/palm_detector/palm_detector_node.py` | The detector node. Runs MediaPipe on each image and publishes the hand state and position |
| `src/palm_detector/palm_detector/stream_reader.py` | Finds the camera server and reads the stream in the background, keeping only the newest image |
| `src/palm_detector/palm_detector/hand_logic.py` | Open or fist: counts the fingers whose tip is farther from the wrist than the middle joint. Also the palm centre and smoothing |
| `src/palm_teleop/palm_teleop/palm_teleop_node.py` | The teleop node. Moves the arm to the ready pose at the start, then turns the hand motion into Servo commands. Has the `go_ready` service |
| `src/palm_teleop/palm_teleop/mapping.py` | The math: hand movement to TCP target, speed limits, and the optional joystick mode |
| `src/palm_teleop/launch/palm_control.launch.py` | Starts both nodes together, with the settings listed above |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/` | Standard ROS 2 Python package files (name, dependencies, how to install the nodes) |
| `docs/` | The sketches, and `sensing.md`: what is sensed and why there is no point cloud |
| `PROMPTS.md` | The questions I asked the AI while building this, and what came out of them |
