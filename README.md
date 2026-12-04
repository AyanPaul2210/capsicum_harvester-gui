# CapRobo: ROS 2 Humble on Raspberry Pi 5 (Docker)

This repository runs inside a custom Docker container (`caprobo`) designed for the Raspberry Pi 5 (ARM64). It handles the OS mismatch (Ubuntu 24.04 Host vs. Ubuntu 22.04 Container) and provides full hardware access and GUI support (RViz).

## 🚀 Quick Start (Run this to work)

**1. Enable Graphics (Run on Host)**
*Required once per reboot/login.*

```bash
xhost +local:root
```

**2. Start the Container**
This command mounts your code (`~/ros2_ws`), enables the GPU, and gives access to USB/GPIO.

```bash
docker run -it --privileged --net=host \
    -e DISPLAY=$DISPLAY \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v /dev:/dev \
    -v ~/ros2_ws:/root/ros2_ws \
    caprobo
```

-----

## 🛠️ Development Workflow (Inside the Container)

Once you see the `root@...:/#` prompt, follow this cycle:

### 1\. Activate the Environment

You **must** run these two commands in every new terminal window:

```bash
# 1. Load ROS 2 Humble core
source /opt/ros/humble/setup.bash

# 2. Load your CapRobo workspace
source /root/ros2_ws/install/setup.bash
```

### 2\. Build Your Code

If you edit C++ or Python files in `src/`, rebuild the workspace:

```bash
cd /root/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### 3\. Visualizing

To open RViz (ensure you are using Remote Desktop, not plain SSH):

```bash
ros2 launch robot_description rviz.launch.py
```

## 📦 Container Maintenance

If you install new packages (like `sudo apt install ros-humble-gazebo...`) inside the container, they will vanish when you exit unless you commit them.

**To save changes permanently:**

1.  Keep the container running.
2.  Open a **new** terminal on the Pi.
3.  Find the ID: `docker ps`
4.  Save it: `docker commit <CONTAINER_ID> caprobo`

## Launch Node:

To launch a node, for example, full_system.launch.py, you can use:

```bash
ros2 launch robot_control full_system.launch.py
```

---

## 🚗 Car Motor Control

The robot base uses a DC motor connected to the Arduino:
- **DIR pin → 44** (direction)
- **PWM pin → 45** (speed, currently set to `120` out of 255)

The car is controlled by `car_control_node.py` which is included in `harvester.launch.py`.
It has two modes: **Auto** and **Manual**.

---

### 🤖 Auto Mode (Default)

The system drives autonomously in a repeating cycle:

```
MOVE FORWARD (2 sec)
        ↓
    STOP CAR
        ↓
DETECTION ON — wait up to 10 sec for capsicum
        ↓               ↓
  Found capsicum     Nothing found
        ↓               ↓
 Full harvest cycle  Move again (repeat)
 (grab → cut → drop → home)
        ↓
  Repeat cycle
```

**While the car is moving, detection is OFF.** As soon as it stops, YOLO turns on and scans for up to 10 seconds. If a capsicum is found the full grab/cut/drop/home sequence runs, then the car moves again.

**Launch in Auto mode (default — via launch file):**

```bash
ros2 launch robot_control harvester.launch.py
```

or explicitly:

```bash
ros2 launch robot_control harvester.launch.py car_mode:=auto
```

**Run standalone (without launch file):**

```bash
ros2 run robot_control car_control_node.py --ros-args -p car_mode:=auto
```

> ⚠️ **ROS 2 parameter syntax:** Always use `--ros-args -p param:=value`.
> Do NOT use `car_mode:=auto` directly after the node name — that is old ROS 1 syntax and will be silently ignored.

---

### 🕹️ Manual Mode

The car is driven by keyboard. Detection and the full harvest sequence continue to work **normally regardless of car movement.**

**Launch in Manual mode (via launch file — recommended):**

```bash
ros2 launch robot_control harvester.launch.py car_mode:=manual
```

**Run standalone (without launch file):**

```bash
ros2 run robot_control car_control_node.py --ros-args -p car_mode:=manual
```

> ⚠️ **Common mistake:** `ros2 run robot_control car_control_node.py car_mode:=manual` is WRONG — this is deprecated ROS 1 syntax and the node will silently default to `auto`. Always use `--ros-args -p`.

When launched in manual mode, an **xterm window** will pop up automatically (via launch file). Use that window for keyboard control:

| Key | Action        |
|-----|---------------|
| `W` | Move Forward  |
| `S` | Move Backward |
| `Z` | Stop Car      |
| `Q` | Quit node     |

> **Note:** The xterm window must be in focus for key presses to register.
> If xterm is not installed, run inside the container: `apt install xterm -y` then `docker commit <ID> caprobo`

> **Standalone manual mode:** When running via `ros2 run`, the keyboard input happens directly in the same terminal (no xterm needed).

---

### ⚙️ Tuning Car Speed

The speed is set in the Arduino sketch (`Arduino_code.ino`):

```cpp
#define CAR_SPEED 120  // 0–255 (currently ~47% speed)
```

Change this value and re-flash the Arduino to adjust speed.
If the car moves in the **wrong direction**, swap `HIGH`/`LOW` in the `C:FORWARD` / `C:BACK` block in `parseAndMove()`, or physically swap the motor wires on the driver board.

---

## Manual MoveIt Pose Goal (RViz)

The `/target_pose` topic is no longer used. To send a manual pose goal, use RViz Motion Planning:

1. Open a new terminal and source the workspace:

```bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
```

2. Start RViz (connected to the running MoveIt instance):

```bash
rviz2 -d $(ros2 pkg prefix robot_control)/share/robot_control/config/moveit.rviz
```

3. In RViz:

* Set **Fixed Frame** to `world`.
* Add **MotionPlanning** display (if not already loaded).
* Select **Planning Group**: `arm`.
* Use the **Interactive Marker** or set the **Goal State** pose values.
* Click **Plan and Execute**.


## Manual IK Command

If you want to give the IK command manually, you can do it by using another terminal and giving coordinates like this: 
```bash
ros2 topic pub /target_pose geometry_msgs/msg/PoseStamped "{
  header: {frame_id: 'link1'},
  pose: {
    position: {x: 0.00, y: 0.12, z: 0.45},
    orientation: {x: 0, y: 0, z: 0, w: 1}
  }
}" --once
```
## Might Be Useful

**If you change the package.xml, then make sure to run the following (first run the last two lines if still not working, run the full code)**

```bash
apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -yapt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

**If you added a new launch file, don't forget to edit the CMakeList.txt file**

Current CMakeList.txt of controls: 

```bash
install(
  PROGRAMS scripts/ik.py scripts/detection_node.py scripts/serial_bridge_node.py
  DESTINATION lib/${PROJECT_NAME}
)
```
**Always make sure to make the script executable and then only build**

For Docker, the execution code needs to be like this:

```bash
chmod +x /root/ros2_ws/src/capsicum_harvester/robot_control/scripts/detection_node.py
```

**For checking which serial port to use for the launch file, use this:**

```bash
ls /dev/ttyACM* /dev/ttyUSB*
```

and to give read and write rights, use this

```bash
sudo chmod 666 /dev/ttyACM0
```

## 🚀 Running the MoveIt 2 Integrated System

### 1. Build the Workspace
Ensure your environment is fresh and all dependencies are linked:
```bash
cd ~/ros2_ws
rm -rf build/ install/ log/
colcon build --symlink-install
source install/setup.bash

```

### 2. Launch the Full System

This will start the Camera, YOLO detection, MoveIt Motion Planning, and the Serial Bridge to the Arduino:

```bash
# Ensure your Realsense and Arduino are plugged in
ros2 launch robot_control moveit_system.launch.py

```

### 3. Verification in RViz

* **Fixed Frame:** Ensure it is set to `world`.
* **Add Displays:** Add `RobotModel` and `MotionPlanning`.
* **Targeting:** Once the YOLO node detects a 'capsicum', you will see a 'Planned Path' in RViz. If the path is green, MoveIt will automatically send the command to the Arduino via the Serial Bridge.

### 4. Troubleshooting

* **IK Failures:** If planning fails, check the terminal. Because it is a 5-DOF arm, ensure the target is within physical reach.
* **Serial Errors:** If the robot doesn't move, ensure `/dev/ttyACM0` has the correct permissions: `sudo chmod 666 /dev/ttyACM0`.
