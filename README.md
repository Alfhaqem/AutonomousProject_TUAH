# TUAH campus patrol robot

TUAH is a four-wheeled robot that patrols the UMPSA Pekan campus in simulation. It drives from the main gate to each checkpoint, looks around with its camera, saves photos, and drives back to the gate. It drives around things in its lane. If there is no room to pass, it stops and waits until the road is clear.

For our BFM4523 Autonomous Robotic System project we measured the robot, modelled it for RViz and Gazebo, added the camera head, and wrote the patrol software in ROS 2.

Group members:

- Aliff Haqem Bin Mohd Redzwan (FB23007)
- Nur Farah Balqis Binti Mohd Najib (FB23033)
- Muhammad Solihin Bin Elham (FB23034)
- Muhammad Amirul Syukri Bin Mohamed Salim (FB23013)

![One recorded lap of the south route](docs/south_lap.png)

The blue line is where TUAH drove on one recorded lap of the south route, 8.1 km with six stops. The orange line is where it would think it was if it only counted wheel turns, which is why it also uses an IMU and GPS.

## What you need

- ROS 2 Lyrical on Ubuntu 26.04, with Gazebo (`gz sim`). This is what we developed and tested on. ROS 2 Jazzy on Ubuntu 24.04 with Gazebo Harmonic also works, see below.
- A graphics card helps. The campus is large, and Gazebo can freeze on integrated graphics.

We checked Jazzy in a Docker container without the Gazebo and RViz windows. The packages built, all sensors published, and TUAH drove about 150 m with our patrol node and about 45 m with Nav2. We did not drive a full lap there.

## Install and build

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

## Run a patrol

```bash
ros2 launch tuah_patrol patrol.launch.py laps:=1
```

Gazebo and RViz open, and TUAH starts driving by itself once the campus has loaded. If it is still standing at the gate after two minutes, press Ctrl+C and launch again.

Keep `laps:=1` for a demo. The default is 5 laps, which takes about 5 hours.

| Option | Values | Default |
|---|---|---|
| `route` | `north` (6.4 km) or `south` (8.1 km) | `north` |
| `mode` | `follow_route` (our own node) or `nav2` | `follow_route` |
| `laps` | 1 or more | `5` |
| `record` | `true` saves a bag in `~/tuah_ws/bags` | `false` |

Nav2 only works on the north route, because its map does not cover the south of the campus.

On a computer with both Intel and NVIDIA graphics, put this in front of the launch command to use the NVIDIA card:

```bash
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
```

### Put a box on the road

While TUAH is still near the gate, put a box on the road 150 m ahead:

```bash
ros2 run ros_gz_sim create -world umpsa_campus -name box1 -x -835.1 -y -559.1 -z 1.0 -string '<sdf version="1.9"><model name="box1"><static>true</static><link name="l"><collision name="c"><geometry><box><size>1 1 3</size></box></geometry></collision><visual name="v"><geometry><box><size>1 1 3</size></box></geometry></visual></link></model></sdf>'
```

TUAH moves to the right, passes the box and goes back to its lane. If you make the box 8 m wide (`<size>1 8 3</size>` in both places), the road is closed. TUAH then stops about 3 m before it, sends an alert after 10 seconds, and drives on 2 seconds after you remove it:

```bash
gz service -s /world/umpsa_campus/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "box1" type: MODEL'
```

The box has to be taller than 1.7 m. That is the height of the LiDAR, and it cannot see anything lower.

### Watch what it is doing

```bash
ros2 topic echo /patrol_status
ros2 topic echo /patrol_alert
```

The status shows the lap, the next checkpoint and the distance left. Alerts are sent when TUAH is blocked, leaves the route or leans more than 5 degrees. Checkpoint times, position errors and photos are saved in `~/tuah_ws/logs`.

## Drive it yourself

Start the simulation without the patrol:

```bash
ros2 launch tuah_gazebo gazebo.launch.py
```

Then in a second terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Press `k` to stop. TUAH keeps following the last command until it gets a new one.

Turn the camera head left with this command. The angle is in radians, up to 1.57 each way:

```bash
ros2 topic pub --once /camera_pan std_msgs/msg/Float64 "{data: 1.0}"
```

To see only the robot model and its joints in RViz:

```bash
ros2 launch tuah_description display.launch.py
```

## Mapping and Nav2

Both need `gazebo.launch.py` running first.

To build a map while you drive:

```bash
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$HOME/tuah_ws/install/tuah_gazebo/share/tuah_gazebo/config/slam.yaml use_sim_time:=true
```

To send TUAH to a point on the saved map, start Nav2 and click **2D Goal Pose** in RViz:

```bash
ros2 launch tuah_gazebo nav2.launch.py
```

## Results

All of these are from the simulation in December 2026. Positions are compared with TUAH's true position in Gazebo.

| | Our node, north | Our node, south | Nav2, north |
|---|---|---|---|
| Laps finished without help | 5 of 5 | 2 of 2 | 1 of 1 |
| Time for one lap from the gate | 63 min | 82 min | 73 min |
| Average distance from the checkpoint | 0.38 m | 0.37 m | 0.48 m |
| Contact with buildings | 0 | 1 light touch on the first lap, 0 on the second | 0 |
| Smallest gap to a box on the road | 0.63 m driving around it, 3.09 m when it stops | not tested | 0.90 m (drives around) |

The north times are not a direct race. Our node drives at 2.0 m/s and Nav2 is limited to 1.5 m/s. Nav2 also takes the shortest way through the roundabouts, against the traffic in one direction, because it does not know road rules.

The touch on the first south lap happened while TUAH was turning at Pusat Keselamatan. We moved that stop and drove the whole lap again without contact. The picture above shows the second lap. TUAH leaned 7 degrees for a moment at the kerb before that stop, but it did not get stuck.

To get the numbers and graphs from your own recording:

```bash
python3 ~/tuah_ws/src/AutonomousProject_TUAH/tuah_patrol/scripts/evaluate.py <bag folder> <log folder> <results folder>
```

## What is in here

| Folder | Contents |
|---|---|
| `tuah_description` | Robot model (URDF), meshes and RViz settings |
| `tuah_gazebo` | Campus world, sensor bridge, position filter, SLAM and Nav2 settings, maps |
| `tuah_patrol` | Patrol node, logger, alerts, RViz markers, routes and the evaluation script |
| `blender` | Scripts and data that build the campus |

The campus is flat in the source data, so we added uneven ground of up to 0.5 m.

## Data and licence

Roads and campus layout: © OpenStreetMap contributors, under the ODbL. Building outlines: Overture Maps Foundation. The three ROS packages use the Apache 2.0 licence.
