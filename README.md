# TUAH campus patrol robot

TUAH is a four-wheeled robot that patrols the UMPSA Pekan campus in simulation. It drives from the main gate to each checkpoint, looks around with its camera, moves its arm, saves photos, and drives back to the gate. It drives around things in its lane, also low ones like a dog. If there is no room to pass, it stops and waits until the road is clear. It also waits for things that move, and sends an alert with a photo when the camera sees a person.

For our BFM4523 Autonomous Robotic System project we measured the robot, modelled it for RViz and Gazebo, added the camera head, a three-joint arm and a second LiDAR near the ground, and wrote the patrol software in ROS 2.

Group members:

- Aliff Haqem Bin Mohd Redzwan (FB23007)
- Nur Farah Balqis Binti Mohd Najib (FB23033)
- Muhammad Solihin Bin Elham (FB23034)
- Muhammad Amirul Syukri Bin Mohamed Salim (FB23013)

![One recorded lap of the campus](docs/campus_lap.png)

The blue line is where TUAH drove on one recorded lap, 9.4 km with seven checkpoints. The grey line under it is the planned route.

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
ros2 launch tuah_patrol patrol.launch.py
```

Gazebo and RViz open, and TUAH starts driving by itself once the campus has loaded. If it is still standing at the gate after two minutes, press Ctrl+C and launch again.

The patrol goes around the whole campus: 9.5 km with seven checkpoints and back to the main gate. One lap takes about 100 minutes.

| Option | Values | Default |
|---|---|---|
| `mode` | `follow_route` (our own node) or `nav2` | `follow_route` |
| `laps` | 1 or more | `1` |
| `record` | `true` saves a bag in `~/tuah_ws/bags` | `false` |
| `people` | `true` lets people walk across the road at random places | `false` |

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

The LiDAR on the mast sees the box from 12 m, but only if it is taller than 1.7 m. For a low box, change the size to `<size>0.8 0.4 0.6</size>` in both places and `-z 1.0` to `-z 0.1`. The low LiDAR in the nose sees it from about 4 m, so TUAH first stops and then drives around it. It cannot see things lower than about 0.4 m. Both modes use the low LiDAR.

TUAH only drives around things that stand still. If something moves, or is closer than 2.5 m, TUAH waits for it to leave. It does not drive backwards, so something that keeps coming can still reach it.

### People on the road

```bash
ros2 launch tuah_patrol patrol.launch.py people:=true
```

Every 100 to 400 m a person walks across the lane about 12 m in front of TUAH. The place, side and speed are random. TUAH waits until the person has passed, sends an alert and saves a photo. The distances are in `patrol.yaml` under `random_people`. There is one person at a time, and only on straight road away from walls and checkpoints.

### Put one person at a fixed place

```bash
ros2 run ros_gz_sim create -world umpsa_campus -name person1 -x -835.1 -y -559.1 -z -0.1 -file $(ros2 pkg prefix tuah_gazebo)/share/tuah_gazebo/models/person/model.sdf
```

The people detector looks at the camera image once a second. When it finds a person in two images in a row, it sends a PERSON alert and saves the photo in `~/tuah_ws/logs/people`. The topic `/camera/people` shows the image with a box around each person. The detector is the HOG people detector from OpenCV.

### Watch what it is doing

```bash
ros2 topic echo /patrol_status
ros2 topic echo /patrol_alert
```

The status shows the lap, the next checkpoint and the distance left. Alerts are sent when TUAH is blocked, leaves the route, leans more than 5 degrees or sees a person. Checkpoint times, position errors and photos are saved in `~/tuah_ws/logs`.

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

The arm has three joints: `/arm_turn` (-1.57 to 1.57), `/arm_shoulder` (0 to 1.57) and `/arm_elbow` (0 to 3.14). All at 0 means folded on the roof. To point it straight out to the left, turn it and then open the elbow:

```bash
ros2 topic pub --once /arm_turn std_msgs/msg/Float64 "{data: 1.57}"
ros2 topic pub --once /arm_elbow std_msgs/msg/Float64 "{data: 3.14}"
```

Send 0.0 to both to fold it again before you drive. The patrol node folds it by itself. The arm has no gripper, so it cannot pick things up.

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

| One lap of the whole campus | Our node | Nav2 |
|---|---|---|
| Finished without help | yes | yes |
| Distance | 9.42 km | 9.19 km |
| Time | 104 min | 116 min |
| Average distance from the checkpoint | 0.39 m | 0.45 m |
| Contact with buildings | 0 | 0 |
| Smallest gap to a tall box | 0.63 m driving around it, 3.09 m when it stops | 0.90 m (drives around) |
| Smallest gap to a low box | 0.35 m | 0.75 m |

The Nav2 lap was driven before we added the arm. Nav2 drives a shorter way because it does not know the traffic rules. On the way back it goes around the main roundabout in the wrong direction. Its speed limit is 1.5 m/s and ours is 2.0 m/s, so the times are not a direct comparison.

The boxes were tested in separate short runs. The largest lean of our node on the campus lap was 4.7 degrees. An earlier version took some sharp bends too wide and leaned 7 degrees, so TUAH now stays slow until the turn is finished.

Before this lap we tested our node on two shorter routes. It drove five laps in a row (29 km) on one of them. On the other, a corner of TUAH lightly touched the building at Pusat Keselamatan while turning, so we moved that stop.

To get the numbers and graphs from your own recording:

```bash
python3 ~/tuah_ws/src/AutonomousProject_TUAH/tuah_patrol/scripts/evaluate.py <bag folder> <log folder> <results folder>
```

## What is in here

| Folder | Contents |
|---|---|
| `tuah_description` | Robot model (URDF), meshes and RViz settings |
| `tuah_gazebo` | Campus world, person model, sensor bridge, position filter, SLAM and Nav2 settings, maps |
| `tuah_patrol` | Patrol node, logger, alerts, people detector, random people, RViz markers, routes and the evaluation script |
| `blender` | Scripts and data that build the campus |

The campus is flat in the source data, so we added uneven ground of up to 0.5 m.

## Data and licence

Roads and campus layout: © OpenStreetMap contributors, under the ODbL. Building outlines: Overture Maps Foundation. The three ROS packages use the Apache 2.0 licence.
