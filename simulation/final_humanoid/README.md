# Final Humanoid — ROS 2

Converted from the supplied SolidWorks ROS 1 description package. The package
name is now `final_humanoid` (ROS package names cannot contain spaces).

## 1. Install dependencies

Use Ubuntu with ROS 2 Desktop already installed. Select the command for your
installed ROS distribution (check `echo $ROS_DISTRO` after sourcing ROS).

**ROS 2 Humble / Ubuntu 22.04 (Gazebo Classic 11):**

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-robot-state-publisher ros-humble-joint-state-publisher-gui ros-humble-rviz2 python3-colcon-common-extensions
```

**ROS 2 Jazzy / Ubuntu 24.04 (Gazebo Harmonic):**

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 python3-colcon-common-extensions
```

Humble defaults to Classic, while Jazzy defaults to modern Gazebo. Classic
is a legacy simulator; use Jazzy/Harmonic for new installations. The modern
backend is written for Harmonic or newer, not Fortress.

## 2. Build

Extract the ZIP and put the `final_humanoid` directory directly in `~/ros2_ws/src/`.
Do not keep the old ROS 1 package in the same workspace. In a terminal with the
correct ROS 2 distribution sourced:

```bash
mkdir -p ~/ros2_ws/src
# If the ZIP was extracted into Downloads:
cp -r ~/Downloads/final_humanoid ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --symlink-install --packages-select final_humanoid
source install/setup.bash
```

## 3. Run Gazebo and RViz simultaneously

```bash
ros2 launch final_humanoid simulation.launch.py
```

The launch file starts the simulator, spawns the robot, starts
`robot_state_publisher`, publishes simulation joint states and opens RViz.
The RViz fixed frame is `base_link`: RViz follows joint articulation relative
to the robot base, not the robot's global motion through the Gazebo world.

Optional switches:

```bash
ros2 launch final_humanoid simulation.launch.py gazebo_backend:=classic
ros2 launch final_humanoid simulation.launch.py gazebo_backend:=gz
ros2 launch final_humanoid simulation.launch.py gui:=false rviz:=false
ros2 launch final_humanoid simulation.launch.py spawn_z:=0.35
```

Use the backend matching your installed simulator. The first two examples are
alternatives, not simultaneous commands. `gazebo.launch.py` is also an alias
for the combined launch.

## 4. RViz only (joint slider)

```bash
ros2 launch final_humanoid display.launch.py
```

Only the original `ankle2_R_joint` has a slider. Do not run the RViz-only
launch at the same time as the simulation launch, because both publish robot
state. The simulator supplies actual joint states in the combined launch.

## 5. Verify in a second terminal

Source your ROS distribution and workspace first, then:

```bash
ros2 node list
ros2 topic list
ros2 topic echo /joint_states --once
ros2 topic echo /clock --once
ros2 run tf2_ros tf2_echo base_link ankle2_R_link
```

Expected: `/robot_description`, `/joint_states`, `/tf`, `/tf_static`, and `/clock`
when Gazebo is running. `/clock` is not expected in RViz-only mode.

## Model and migration notes

- All 11 original STL meshes are retained without alteration; all 11 links and
  10 joint names/types are retained (9 fixed joints and 1 continuous joint).
- Corrected the CAD root orientation and translated the root to the torso.
  Recentered three distant fixed-link frames while preserving geometry and
  the original continuous joint axis. Removed zero-length axes on fixed joints.
- The original base inertial origin appeared to use a different axis convention
  from the STL; it was mapped to the upright convention consistently with the
  mesh bounds. Original masses and inertia tensor values are retained. The
  inferred base inertia orientation is not experimentally verified.
- `spawn_z` defaults to 0.31 m, giving the feet approximately 12 mm clearance
  above the ground at zero joint angle.
- This is a passive simulation, not a walking controller. The robot may fall
  under gravity. No actuator limits, extra movable joints, or controllers were
  invented. For full humanoid motion, export the correct CAD joint axes and
  limits, then add actuators and ros2_control.
- `cad_source/` contains the original CAD URDF, CSV and joint list for reference
  only. These files are not installed or used by the launch files.
- Gazebo and RViz were not available in the conversion environment. Python/XML,
  YAML, mesh references, link/joint topology and transformed geometry were
  checked statically; a real ROS 2 build and simulator test are still required.

## Structure

```
final_humanoid/
├── CMakeLists.txt
├── package.xml
├── launch/
│   ├── simulation.launch.py    # Gazebo + RViz
│   ├── gazebo.launch.py        # Alias for the combined launch
│   └── display.launch.py       # RViz + joint sliders only
├── urdf/final_humanoid.urdf
├── meshes/                    # Original STL models
├── config/                    # Joint list and modern Gazebo bridge
├── rviz/humanoid.rviz
├── worlds/humanoid.sdf
└── cad_source/                # Original CAD export, reference only
```

ROS/Gazebo references:
- https://gazebosim.org/docs/harmonic/ros2_interop/
- https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/
