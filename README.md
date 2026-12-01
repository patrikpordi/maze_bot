# maze_bot — ROS 2 + Gazebo class package

A small differential-drive robot in a 6 × 6 m Gazebo maze. It has a 360° lidar, a front camera,
an IMU and ArUco markers on the walls.
- **Slides:** [Lecture slides](https://docs.google.com/presentation/d/1IcTKEqVagxb2AG9sXe8DjJQhEayHv9wg/edit?usp=sharing&ouid=110871996945656347657&rtpof=true&sd=true)

The repo holds two ROS 2 packages:

- **`maze_bot`** (Python): the simulation (launch file, world, URDF, markers) and the Python nodes.
- **`maze_bot_cpp`** (C++): the same three nodes in C++, with the same topics and parameters.
  Pick either language. Don't run both versions of a node at once.

| Part | What you run |
|---|---|
| Simulation + RViz | `ros2 launch maze_bot sim.launch.py` |
| Teleop | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |
| Plotting (live and rosbags) | PlotJuggler 4: `~/PlotJuggler/run.sh` (see install) |
| TF as 4×4 matrices | `ros2 run maze_bot tf_matrix` or `ros2 run maze_bot_cpp tf_matrix` |
| ArUco + transform chain | `ros2 run maze_bot aruco_tf` or `ros2 run maze_bot_cpp aruco_tf` |
| Navigation with a map (Nav2) | `ros2 launch maze_bot nav.launch.py` + `ros2 run maze_bot nav_to_exit` |
| Autonomous left-hand wall follower | `ros2 run maze_bot wall_follower` or `ros2 run maze_bot_cpp wall_follower` |

Tested with **ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8)**. That's the recommended pair for Ubuntu 24.04.
For ROS 2 Lyrical on Ubuntu 26.04 (Gazebo Jetty) it should work as is, but that combination is untested.

---

## 1. Install (Ubuntu 24.04, do this BEFORE class)

Official instructions, for reference (the commands below follow them):

- **ROS 2 Jazzy:** [Ubuntu (deb packages) installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- **Gazebo Harmonic with ROS 2:** [Installing Gazebo with ROS](https://gazebosim.org/docs/harmonic/ros_installation/).
  Since Jazzy, Gazebo comes from the ROS apt repository as `ros-jazzy-ros-gz`, so there is no
  separate Gazebo install.

```bash
# --- ROS 2 Jazzy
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
  ros-jazzy-tf2-tools \
  ros-jazzy-cv-bridge \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  python3-opencv \
  libopencv-dev \
  libeigen3-dev

echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### PlotJuggler 4 (build from source)

We use PlotJuggler 4.2.0 built from its git repo, not the older `ros-jazzy-plotjuggler-ros`
package. These steps follow the repo's
[docs/BUILDING.md](https://github.com/PlotJuggler/PlotJuggler/blob/4.2.0/docs/BUILDING.md).

```bash
sudo apt-get install -y \
  build-essential cmake ninja-build git pkg-config ccache \
  python3 python3-pip python3-venv \
  libgl1-mesa-dev libegl1-mesa-dev libxkbcommon-dev \
  libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 \
  libxcb-randr0 libxcb-render-util0 libxcb-shape0 libxcb-xinerama0 \
  libxcb-xkb1 libxkbcommon-x11-0 libfontconfig1 libdbus-1-3 \
  libva-dev libdrm-dev xvfb zstd

cd ~    # NOT inside ~/ros2_ws/src: it is a plain CMake project, not a colcon package
git clone --recurse-submodules --branch 4.2.0 https://github.com/PlotJuggler/PlotJuggler.git
cd PlotJuggler
python3 -m venv .venv
source .venv/bin/activate        # (do NOT source ROS in this terminal while building)
python -m pip install 'cmake>=3.25,<4' 'conan>=2,<3' 'aqtinstall>=3.3'
conan profile detect             # only if you have no Conan profile yet
./scripts/install_qt6.sh
./build.sh --no-tests
./run.sh                         # starts plotjuggler4
```

ROS 2 streaming should already be there (**Sources → ROS 2 Topic Subscriber**). If it or the
MCAP file loader is missing, install it from **File → Marketplace**. To stream live topics,
run `~/PlotJuggler/run.sh` from a terminal where you have run `source /opt/ros/jazzy/setup.bash`,
using the same `ROS_DOMAIN_ID` as the simulation.

**Smoke test** (both should work before class):
```bash
ros2 run demo_nodes_cpp talker          # Ctrl-C after a few messages
gz sim shapes.sdf                       # a Gazebo window with shapes
```

## 2. Build the package

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
# clone / unzip the repo here -> ~/ros2_ws/src/maze_bot/{maze_bot,maze_bot_cpp}
cd ~/ros2_ws
colcon build --symlink-install   # builds both packages
colcon test --packages-select maze_bot_cpp && colcon test-result --verbose   # optional: C++ unit tests
source install/setup.bash        # in EVERY new terminal (or add it to ~/.bashrc)
```

## 3. Run it

```bash
# T1: Gazebo + robot + bridge + RViz
ros2 launch maze_bot sim.launch.py
#     options: rviz:=false   headless:=true (no Gazebo GUI, for weak laptops)   record:=true

# T2: drive it (keep this terminal focused; i = forward, j/l = turn, k = stop)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# T3: ArUco detection + transform chain (prints 4x4 matrices)
ros2 run maze_bot aruco_tf --ros-args -p use_sim_time:=true

# T4: autonomous - close teleop first (both publish /cmd_vel)!
ros2 run maze_bot wall_follower --ros-args -p use_sim_time:=true
#     live tuning:  ros2 param set /wall_follower wall_dist 0.35
#     pause:        ros2 param set /wall_follower enabled false   (sends one stop command)
```

> **C++ instead of Python:** use `maze_bot_cpp` in T3/T4, e.g.
> `ros2 run maze_bot_cpp wall_follower --ros-args -p use_sim_time:=true`. The parameters and
> topics are identical, so the `ros2 param set` lines work unchanged.

> **Parameter types are strict.** The numeric parameters are floats, so
> `ros2 param set /wall_follower kp 3` is rejected - write `3.0`.

Useful introspection:
```bash
ros2 topic list / echo /scan --once / hz /camera/image_raw
gz topic -l                                  # the Gazebo side of the bridge
ros2 run rqt_graph rqt_graph
ros2 run tf2_tools view_frames               # writes frames_<date>.pdf
ros2 run tf2_ros tf2_echo base_link camera_optical_link
ros2 run maze_bot tf_matrix --ros-args -p parent:=odom -p child:=camera_link
```

### Recording and replaying (rosbag)

```bash
# record together with the sim ...
ros2 launch maze_bot sim.launch.py record:=true                  # + record_camera:=true for images
# ... or start/stop a recording any time in its own terminal (Ctrl-C to stop)
ros2 launch maze_bot record.launch.py                            # -> ./maze_bot_<date>_<time>/
ros2 launch maze_bot record.launch.py bag:=run1 camera:=true     # own name, with images

ros2 bag info run1                                               # topics, counts, duration
ros2 bag play run1                                               # replay - no Gazebo needed
```

- Bags are MCAP files. Open the `.mcap` file inside the bag folder in PlotJuggler (needs the MCAP loader from the Marketplace).
- Without images a bag takes well under 1 MB/s. With `camera:=true` it takes about **14 MB/s**.
- Bag timestamps are Gazebo time, and `/clock` is recorded. During replay, start nodes and RViz
  with `use_sim_time:=true`. Example: record with `camera:=true`, then replay and run
  `ros2 run maze_bot aruco_tf --ros-args -p use_sim_time:=true` on the recording.
- When you stop the recorder with Ctrl-C, launch prints `process has died ... exit code 2`.
  That's normal: it is how `ros2 bag` exits after Ctrl-C, and the bag is complete.
- Edit the topic list in `maze_bot/launch/record.launch.py` to record more or less.

### The robot in PlotJuggler's 3D view

PlotJuggler 4 can draw the robot model (URDF), TF, the lidar point cloud and the Nav2 map next
to your plots. The easiest way is from a recorded bag, which contains `/robot_description` and TF:

1. Open the bag's `.mcap` file in PlotJuggler.
2. Click **3D** in an empty panel, or drag a topic onto it. Then drag `/tf`, `/tf_static`,
   `/scan` (and `/map` if Nav2 was running) onto the 3D view.
3. Open the view's settings. Click inside the 3D view, then click **Toggle right panel**, the
   right-most of the three panel icons at the top right of the window. (Right-clicking empty
   space → **Open Settings** also works, but right-clicking a TF frame's axes opens that frame's
   menu instead.) Under **Transforms and RobotModel** → **Model/URDF**, choose **Topic** →
   `/robot_description` and click "Add a robot model".
4. Set the fixed frame (top-left combo) to `odom`, or to `map` with Nav2. **Camera → Follow frame**
   `base_link` keeps the robot in view. Right-click a frame to "Create trail" of its path.
5. Scrub the timeline: the robot, the scan and your plots all move together.

**Live streaming (ROS 2 Topic Subscriber):** `/robot_description` is published only once, when the
robot starts, so a live subscriber never receives it ("No robot description topic in this
dataset."). Load the model from a file instead: **Model/URDF → File** → `~/maze_bot.urdf`, made with
```bash
xacro $(ros2 pkg prefix maze_bot)/share/maze_bot/urdf/maze_bot.urdf.xacro > ~/maze_bot.urdf
```
Both `/scan` and `/scan/points` can be shown in the 3D view.

### Navigation (Nav2)

```bash
# T1: the simulation, without its RViz (Nav2 opens its own)
ros2 launch maze_bot sim.launch.py rviz:=false
# T2: Nav2 on the known map (AMCL localisation, robot starts localised at the spawn point)
ros2 launch maze_bot nav.launch.py
# T3: drive out of the maze, or click "Nav2 Goal" in RViz
ros2 run maze_bot nav_to_exit --ros-args -p use_sim_time:=true
```

- Nav2 publishes `/cmd_vel`. Don't run teleop or the wall follower at the same time.
- **The map** `maze_bot/maps/maze.yaml` is written by `tools/generate_maze.py` together with the
  world, so it always matches the maze exactly. The map frame is the Gazebo world frame.
- **Parameters** are in `maze_bot/config/nav2_params.yaml`. They are the Jazzy defaults, and every
  change is marked `maze_bot:`. The controller is Regulated Pure Pursuit (not the default MPPI),
  and the robot radius is 0.2 m.
- **SLAM instead of the given map:** `ros2 launch maze_bot nav.launch.py slam:=true`. The map
  starts empty and grows as the lidar sees walls. Nav2 only accepts goals inside the part mapped
  so far, so explore with teleop or with short Nav2 goals (not both at once). Then save it:
  ```bash
  ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$HOME/my_maze'}}"
  ```
  The SLAM map starts at the spawn point, not at the Gazebo origin. `nav_to_exit` only works
  with the given map.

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
maze_bot/                         (repo root)
├── maze_bot/                     Python package
│   ├── launch/sim.launch.py          Gazebo + spawn + bridge + robot_state_publisher (+ RViz, rosbag)
│   ├── launch/record.launch.py       rosbag recording (MCAP)
│   ├── launch/nav.launch.py          Nav2 (AMCL on the known map, or slam:=true)
│   ├── config/nav2_params.yaml       Nav2 parameters (Jazzy defaults, changes marked "maze_bot:")
│   ├── maps/maze.yaml, maze.pgm      exact map, generated with the world
│   ├── urdf/maze_bot.urdf.xacro      robot: links, joints, Gazebo sensors + DiffDrive plugin
│   ├── worlds/maze.sdf               generated maze (do not edit, re-generate instead)
│   ├── models/aruco_*/               ArUco DICT_4X4_50 markers (ids 0-3, 0.20 m)
│   ├── config/bridge.yaml            ros_gz_bridge topic mapping
│   ├── config/maze_bot.rviz          RViz layout
│   ├── maze_bot/wall_follower.py     left-hand rule
│   ├── maze_bot/aruco_tf.py          ArUco -> solvePnP -> T_odom_marker = T_odom_cam @ T_cam_marker
│   ├── maze_bot/nav_to_exit.py       Nav2 simple commander: drive to the exit
│   ├── maze_bot/tf_matrix.py         print any TF as a 4x4 matrix
│   └── tools/generate_maze.py        new maze: change SEED and run, then colcon build
└── maze_bot_cpp/                 C++ package (same nodes, same topics and parameters)
    ├── include/maze_bot_cpp/wall_follower_logic.hpp   the algorithm, no ROS (unit-tested)
    ├── include/maze_bot_cpp/matrix.hpp                4x4 transform helpers (Eigen)
    ├── src/{wall_follower,aruco_tf,tf_matrix}.cpp     the nodes
    └── test/                                          gtest: logic matches the Python version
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
   In C++, check your change with the unit tests in `maze_bot_cpp/test/`.
7. **New maze**: change `SEED` in `maze_bot/tools/generate_maze.py`, re-generate, rebuild. Does it still solve it?
8. **Rosbag**: record a wall-follower run, then open it in PlotJuggler and plot `/wall_follower/error`
   against `/wall_follower/state`. Where does it oscillate? Replay it and watch it in RViz.
9. **Nav2 vs. wall follower**: time both from the start to the exit. Then map the maze with
   `slam:=true`, save the map and compare it with `maps/maze.pgm`. Where is it wrong, and why?

## Troubleshooting

- **Robot doesn't move**: is something else publishing `/cmd_vel`? `ros2 topic info /cmd_vel -v`
- **RViz: "No transform from odom"**: the bridge isn't running, or you forgot `use_sim_time`.
- **Nothing in RViz LaserScan**: set the display's Reliability to *Best Effort*.
- **Black camera / very slow Gazebo in a VM**: enable 3D acceleration, or run `headless:=true` and use RViz.
- **Two people on the same Wi-Fi see each other's robots**: `export ROS_DOMAIN_ID=<your number 1-100>`
  or `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
