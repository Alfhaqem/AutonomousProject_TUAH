# TUAH campus patrol robot

TUAH is a four-wheeled robot that patrols the UMPSA Pekan campus in Gazebo. It leaves the main gate, stops at seven checkpoints to take photos, then drives back to the gate. If something is in its lane, it drives around it. If the whole road is closed, it stops and sends an alert.

Group project for BFM4523 Autonomous Robotic System:

- Aliff Haqem Bin Mohd Redzwan (FB23007)
- Nur Farah Balqis Binti Mohd Najib (FB23033)
- Muhammad Solihin Bin Elham (FB23034)
- Muhammad Amirul Syukri Bin Mohamed Salim (FB23013)

![One recorded lap of the campus](docs/campus_lap.png)

## Install and build

You need Ubuntu with ROS 2 and Gazebo. We made the project on Ubuntu 26.04 with ROS 2 Lyrical. We also did short tests on ROS 2 Jazzy with Gazebo Harmonic. We have not tried other versions.

```bash
mkdir -p ~/tuah_ws/src
cd ~/tuah_ws/src
git clone https://github.com/Alfhaqem/AutonomousProject_TUAH.git
```

If you have the zip file, unzip it into `~/tuah_ws/src` and skip `git clone`. Then install the other packages it needs and build it:

```bash
cd ~/tuah_ws
rosdep install --from-paths src -y --ignore-src
colcon build
source install/setup.bash
```

Every new terminal needs `source ~/tuah_ws/install/setup.bash` before the commands below.

## Run the patrol

```bash
ros2 launch tuah_patrol patrol.launch.py
```

This opens Gazebo and RViz, and TUAH starts driving by itself. One lap takes about 100 minutes. If TUAH is still at the gate after two minutes, press Ctrl+C and launch again.

| Option | Values | Default |
|---|---|---|
| `mode` | `follow_route` (our own node) or `nav2` | `follow_route` |
| `laps` | 1 or more | `1` |
| `people` | `true` makes people walk across the road | `false` |
| `record` | `true` saves a bag in `~/tuah_ws/bags` | `false` |

For example, to add people: `ros2 launch tuah_patrol patrol.launch.py people:=true`

TUAH saves its photos and checkpoint times in `~/tuah_ws/logs`. To see the alerts, run `ros2 topic echo /patrol_alert`.

To see TUAH avoid something, put a box on the road while it is still near the gate:

```bash
ros2 run ros_gz_sim create -world umpsa_campus -name box1 -x -835.1 -y -559.1 -z 1.0 -string '<sdf version="1.9"><model name="box1"><static>true</static><link name="l"><collision name="c"><geometry><box><size>1 1 3</size></box></geometry></collision><visual name="v"><geometry><box><size>1 1 3</size></box></geometry></visual></link></model></sdf>'
```

## Dashboard

Start the patrol first. Then run this in a second terminal and open http://localhost:8080:

```bash
ros2 launch tuah_patrol dashboard.launch.py
```

Press Manual to drive with W, A, S and D. Be careful, because TUAH does not stop for obstacles by itself in this mode. Press Patrol to continue the route. TUAH has to be less than 3 m from it.

## Drive with the keyboard

You need two terminals, one for each command:

```bash
ros2 launch tuah_gazebo gazebo.launch.py
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Move the camera and the arm

Keep the simulation running for these. The first command turns the camera head to the left, and the other two lift the arm. Angles are in radians.

```bash
ros2 topic pub --once /camera_pan std_msgs/msg/Float64 "{data: 1.0}"
ros2 topic pub --once /arm_elbow std_msgs/msg/Float64 "{data: 3.14}"
ros2 topic pub --once /arm_shoulder std_msgs/msg/Float64 "{data: 1.4}"
```

Use `/arm_turn` to turn the arm. Before you drive, fold it by sending 0.0 to all three arm joints.

To look at the robot model in RViz without the simulation:

```bash
ros2 launch tuah_description display.launch.py
```

## SLAM and Nav2

Start `gazebo.launch.py` first. This makes a map while you drive around:

```bash
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$(ros2 pkg prefix --share tuah_gazebo)/config/slam.yaml use_sim_time:=true
```

You can also send TUAH to a point on our saved map. Start Nav2, then click 2D Goal Pose in RViz and choose the point:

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

The roads and campus layout are © OpenStreetMap contributors, under the ODbL. The building outlines are from the Overture Maps Foundation. The three ROS packages use the Apache 2.0 licence.
