# TUAH campus patrol robot

TUAH is a four-wheeled robot that patrols the UMPSA Pekan campus in Gazebo. It leaves the main gate, stops at seven checkpoints to take photos, then drives back to the gate. It drives around things in its lane. If the whole road is closed, it stops and sends an alert.

BFM4523 Autonomous Robotic System group project by:

- Aliff Haqem Bin Mohd Redzwan (FB23007)
- Nur Farah Balqis Binti Mohd Najib (FB23033)
- Muhammad Solihin Bin Elham (FB23034)
- Muhammad Amirul Syukri Bin Mohamed Salim (FB23013)

![One recorded lap of the campus](docs/campus_lap.png)

## Build

You need Ubuntu with ROS 2 and Gazebo. We used Ubuntu 26.04 with ROS 2 Lyrical, and did short tests on ROS 2 Jazzy with Gazebo Harmonic.

Put this folder in `~/tuah_ws/src`, then run:

```bash
cd ~/tuah_ws
rosdep install --from-paths src -y --ignore-src
colcon build
source install/setup.bash
```

Run the last line again in every new terminal, from `~/tuah_ws`.

## Patrol

```bash
ros2 launch tuah_patrol patrol.launch.py
```

Gazebo and RViz open, and TUAH starts driving by itself. A full lap takes about 100 minutes. If it is still at the gate after two minutes, press Ctrl+C and launch again.

Add `mode:=nav2` to drive with Nav2, or `people:=true` to make people cross the road.

Photos and checkpoint times are saved in `~/tuah_ws/logs`.

To see TUAH drive around something, put a box on the road while it is still near the gate:

```bash
ros2 run ros_gz_sim create -world umpsa_campus -name box1 -x -835.1 -y -559.1 -z 1.0 -string '<sdf version="1.9"><model name="box1"><static>true</static><link name="l"><collision name="c"><geometry><box><size>1 1 3</size></box></geometry></collision><visual name="v"><geometry><box><size>1 1 3</size></box></geometry></visual></link></model></sdf>'
```

## Dashboard

Run this in a second terminal during the patrol, then open http://localhost:8080:

```bash
ros2 launch tuah_patrol dashboard.launch.py
```

Press Manual to drive with W, A, S and D. TUAH does not stop for obstacles by itself in this mode. Press Patrol to continue the route. TUAH has to be less than 3 m from it.

## Keyboard, camera and arm

Start the simulation without the patrol:

```bash
ros2 launch tuah_gazebo gazebo.launch.py
```

Drive from a second terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Turn the camera to the left and lift the arm (angles are in radians):

```bash
ros2 topic pub --once /camera_pan std_msgs/msg/Float64 "{data: 1.0}"
ros2 topic pub --once /arm_elbow std_msgs/msg/Float64 "{data: 3.14}"
ros2 topic pub --once /arm_shoulder std_msgs/msg/Float64 "{data: 1.4}"
```

Send 0.0 to `/arm_elbow` and `/arm_shoulder` to fold the arm before you drive.

## Robot model

```bash
ros2 launch tuah_description display.launch.py
```

## SLAM and Nav2

Both need `gazebo.launch.py` running. This makes a map while you drive:

```bash
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$(ros2 pkg prefix --share tuah_gazebo)/config/slam.yaml use_sim_time:=true
```

To use our saved map, start Nav2 and choose a point with 2D Goal Pose in RViz:

```bash
ros2 launch tuah_gazebo nav2.launch.py
```

## Data

Roads and campus layout: © OpenStreetMap contributors (ODbL). Building outlines: Overture Maps Foundation.
