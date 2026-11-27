# maze_bot — ROS 2 + Gazebo class package

A small differential-drive robot in a 6 × 6 m Gazebo maze. It has a 360° lidar, a front camera,
an IMU and ArUco markers on the walls. The package covers:

| Part | What you run |
|---|---|
| Simulation + RViz | `ros2 launch maze_bot sim.launch.py` |
| Teleop | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |
| Plotting | `ros2 run plotjuggler plotjuggler` |
| Foxglove | `ros2 launch maze_bot sim.launch.py foxglove:=true` → ws://localhost:8765 |
| TF as 4×4 matrices | `ros2 run maze_bot tf_matrix` |
| ArUco + transform chain | `ros2 run maze_bot aruco_tf` |
| Autonomous left-hand wall follower | `ros2 run maze_bot wall_follower` |

Tested with **ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8)**. That's the recommended pair for Ubuntu 24.04.
For ROS 2 Lyrical on Ubuntu 26.04 (Gazebo Jetty) it should work as is, but that combination is untested.

---

## 1. Install (Ubuntu 24.04, do this BEFORE class)

```bash
# --- ROS 2 Jazzy (official instructions: docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
sudo apt install software-properties-common curl -y
sudo add-apt-repository universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools

# --- Gazebo Harmonic + bridge, tools used in class
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-plotjuggler-ros \
  ros-jazzy-foxglove-bridge \
  ros-jazzy-tf2-tools \
  python3-opencv

echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Foxglove itself: use the web app at https://app.foxglove.dev (Chrome) or install the desktop app
from https://foxglove.dev/download. You need a free account.

**Smoke test** (both should work before class):
```bash
ros2 run demo_nodes_cpp talker          # Ctrl-C after a few messages
gz sim shapes.sdf                       # a Gazebo window with shapes
```

## 2. Build the package

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
# copy / unzip maze_bot here
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash        # in EVERY new terminal (or add it to ~/.bashrc)
```

## 3. Run it

```bash
# T1: Gazebo + robot + bridge + RViz
ros2 launch maze_bot sim.launch.py
#     options: rviz:=false   foxglove:=true   headless:=true (no Gazebo GUI, for weak laptops)

# T2: drive it (keep this terminal focused; i = forward, j/l = turn, k = stop)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# T3: ArUco detection + transform chain (prints 4x4 matrices)
ros2 run maze_bot aruco_tf --ros-args -p use_sim_time:=true

# T4: autonomous - close teleop first (both publish /cmd_vel)!
ros2 run maze_bot wall_follower --ros-args -p use_sim_time:=true
#     live tuning:  ros2 param set /wall_follower wall_dist 0.35
#     pause:        ros2 param set /wall_follower enabled false
```

Useful introspection:
```bash
ros2 topic list / echo /scan --once / hz /camera/image_raw
gz topic -l                                  # the Gazebo side of the bridge
ros2 run rqt_graph rqt_graph
ros2 run tf2_tools view_frames               # writes frames_<date>.pdf
ros2 run tf2_ros tf2_echo base_link camera_optical_link
ros2 run maze_bot tf_matrix --ros-args -p parent:=odom -p child:=camera_link
```

## 4. Topics

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | ROS → Gazebo |
| `/odom` | nav_msgs/Odometry | Gazebo → ROS |
| `/tf` (odom→base_footprint), `/tf_static` | tf2_msgs/TFMessage | Gazebo / robot_state_publisher |
| `/joint_states` | sensor_msgs/JointState | Gazebo → ROS |
| `/scan`, `/scan/points` | LaserScan, PointCloud2 | Gazebo → ROS |
| `/camera/image_raw`, `/camera/camera_info` | Image, CameraInfo | Gazebo → ROS |
| `/imu` | sensor_msgs/Imu | Gazebo → ROS |
| `/aruco/image`, `/aruco/markers` | Image, MarkerArray | aruco_tf |
| `/wall_follower/{front,left,error,state}` | Float32 / String | wall_follower (for PlotJuggler) |

## 5. Files

```
maze_bot/
├── launch/sim.launch.py          Gazebo + spawn + bridge + robot_state_publisher (+ RViz/Foxglove)
├── urdf/maze_bot.urdf.xacro      robot: links, joints, Gazebo sensors + DiffDrive plugin
├── worlds/maze.sdf               generated maze (do not edit, re-generate instead)
├── models/aruco_*/               ArUco DICT_4X4_50 markers (ids 0-3, 0.20 m)
├── config/bridge.yaml            ros_gz_bridge topic mapping
├── config/maze_bot.rviz          RViz layout
├── maze_bot/wall_follower.py     left-hand rule
├── maze_bot/aruco_tf.py          ArUco -> solvePnP -> T_odom_marker = T_odom_cam @ T_cam_marker
├── maze_bot/tf_matrix.py         print any TF as a 4x4 matrix
└── tools/generate_maze.py        new maze: change SEED and run, then colcon build
```

## 6. Exercises

1. **Teleop**: drive to marker 0 (right in front of you at start). Watch `/scan` and `/odom` in PlotJuggler.
2. **URDF**: move the camera 5 cm up (`camera_joint` in the xacro), rebuild, check with `tf_matrix`.
3. **TF by hand**: get `T_odom_base_link` and `T_base_link_camera_link` with `tf_matrix`, multiply them
   in Python and compare with `T_odom_camera_link`.
4. **ArUco**: marker 0 is at odom ≈ (0.75, 0.00, 0.17). Drive around: does `T_odom_marker` stay the same?
   Visit markers 1–3: they show up 0.2–0.5 m off. Why? (Hint: compare `/odom` with Gazebo's true pose.)
5. **Wall follower**: change `wall_dist`, `kp`, `forward_speed` live. When does it crash or oscillate?
6. **Right-hand rule**: make a right wall follower (mirror the angles and the signs).
7. **New maze**: change `SEED` in `tools/generate_maze.py`, re-generate, rebuild. Does it still solve it?

## Troubleshooting

- **Robot doesn't move**: is something else publishing `/cmd_vel`? `ros2 topic info /cmd_vel -v`
- **RViz: "No transform from odom"**: the bridge isn't running, or you forgot `use_sim_time`.
- **Nothing in RViz LaserScan**: set the display's Reliability to *Best Effort*.
- **Black camera / very slow Gazebo in a VM**: enable 3D acceleration, or run `headless:=true` and use RViz.
- **Two people on the same Wi-Fi see each other's robots**: `export ROS_DOMAIN_ID=<your number 1-100>`
  or `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
