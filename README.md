# TUAH campus patrol robot

TUAH is a four-wheeled robot that patrols the UMPSA Pekan campus in a Gazebo simulation. It drives from the main gate to seven checkpoints, takes photos at each one and returns to the gate. It drives around things in its lane, and stops and sends an alert when the road is closed.

Group project for BFM4523 Autonomous Robotic System:

- Aliff Haqem Bin Mohd Redzwan (FB23007)
- Nur Farah Balqis Binti Mohd Najib (FB23033)
- Muhammad Solihin Bin Elham (FB23034)
- Muhammad Amirul Syukri Bin Mohamed Salim (FB23013)

![One recorded lap of the campus](docs/campus_lap.png)

## Install and build

You need Ubuntu 26.04 with ROS 2 Lyrical and Gazebo. We only did short tests on ROS 2 Jazzy with Gazebo Harmonic.

```bash
mkdir -p ~/tuah_ws/src
cd ~/tuah_ws/src
git clone https://github.com/Alfhaqem/AutonomousProject_TUAH.git
cd ~/tuah_ws
rosdep install --from-paths src -y --ignore-src
colcon build
source install/setup.bash
```

Run `source ~/tuah_ws/install/setup.bash` in every new terminal.

## Run the patrol

```bash
ros2 launch tuah_patrol patrol.launch.py
```

Gazebo and RViz open, and TUAH starts by itself. If it is still at the gate after two minutes, press Ctrl+C and launch again. One lap takes about 100 minutes.

| Option | Values | Default |
|---|---|---|
| `mode` | `follow_route` (our own node) or `nav2` | `follow_route` |
| `laps` | 1 or more | `1` |
| `people` | `true` lets people walk across the road | `false` |
| `record` | `true` saves a bag in `~/tuah_ws/bags` | `false` |

For example: `ros2 launch tuah_patrol patrol.launch.py people:=true`

Photos and checkpoint times are saved in `~/tuah_ws/logs`. To see the alerts, run `ros2 topic echo /patrol_alert`.

To test an obstacle, put a box on the road while TUAH is still near the gate:

```bash
ros2 run ros_gz_sim create -world umpsa_campus -name box1 -x -835.1 -y -559.1 -z 1.0 -string '<sdf version="1.9"><model name="box1"><static>true</static><link name="l"><collision name="c"><geometry><box><size>1 1 3</size></box></geometry></collision><visual name="v"><geometry><box><size>1 1 3</size></box></geometry></visual></link></model></sdf>'
```

## Dashboard

Start the patrol, run this in a second terminal and open http://localhost:8080:

```bash
ros2 launch tuah_patrol dashboard.launch.py
```

Press Manual to drive with W, A, S and D. TUAH does not stop for obstacles by itself in this mode. Press Patrol to continue the route.

## Drive with the keyboard

Run each command in its own terminal:

```bash
ros2 launch tuah_gazebo gazebo.launch.py
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Move the camera and the arm

These need the simulation above. Angles are in radians. The first command turns the camera head to the left, the other two lift the arm:

```bash
ros2 topic pub --once /camera_pan std_msgs/msg/Float64 "{data: 1.0}"
ros2 topic pub --once /arm_elbow std_msgs/msg/Float64 "{data: 3.14}"
ros2 topic pub --once /arm_shoulder std_msgs/msg/Float64 "{data: 1.4}"
```

`/arm_turn` turns the arm. Send 0.0 to all arm joints to fold the arm before you drive.

To see only the robot model in RViz:

```bash
ros2 launch tuah_description display.launch.py
```

## SLAM and Nav2

Start `gazebo.launch.py` first. To build a map while you drive:

```bash
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$HOME/tuah_ws/install/tuah_gazebo/share/tuah_gazebo/config/slam.yaml use_sim_time:=true
```

To send TUAH to a point on the saved map, start Nav2 and click **2D Goal Pose** in RViz:

```bash
ros2 launch tuah_gazebo nav2.launch.py
```

## Folders

| Folder | Contents |
|---|---|
| `tuah_description` | Robot model, meshes and RViz settings |
| `tuah_gazebo` | Campus world, sensors, SLAM and Nav2 settings, maps |
| `tuah_patrol` | Patrol node, alerts, people detector, dashboard and routes |
| `blender` | Scripts and data that build the campus |

## Data and licence

Roads and campus layout: © OpenStreetMap contributors, under the ODbL. Building outlines: Overture Maps Foundation. The three ROS packages use the Apache 2.0 licence.
