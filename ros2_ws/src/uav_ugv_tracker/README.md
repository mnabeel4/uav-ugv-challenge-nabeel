# ROS 2 UAV–UGV tracker

This package targets a single **PX4 v1.15** multirotor in **Gazebo SITL**. The state machine is independent of ROS. The default mission takes off to 5 m above launch height, searches a bounded pattern, tracks fresh UGV poses, holds on dropout, searches again, and resumes when poses return. A separate mission-complete signal distinguishes a waypoint pause from the final stop. At the goal the UAV approaches overhead, descends to 1.5 m, settles for two seconds, shifts 1 m east, and requests PX4 AUTO.LAND. It declares DONE after land and disarm telemetry.

## Interfaces

| Direction | Topic | Type |
|---|---|---|
| UGV input | `/ugv/pose` | `geometry_msgs/PoseStamped`, local ENU frame `map` |
| UGV input | `/ugv/goal_reached` | `std_msgs/Bool`, reliable, continuously published |
| PX4 input to tracker | `/fmu/out/vehicle_local_position`, `vehicle_status`, `vehicle_land_detected` | Corresponding `px4_msgs` telemetry |
| Tracker output to PX4 | `/fmu/in/offboard_control_mode`, `trajectory_setpoint`, `vehicle_command` | Corresponding `px4_msgs` commands |

The pose frame must share the horizontal origin and axes of PX4 local position. The tracker converts ENU to NED at the PX4 boundary. Stamps must come from the same ROS clock and must increase. Samples older than 1 s, future timestamps, and other frame IDs are ignored. PX4 and UGV pose subscriptions use best-effort, volatile durability. Offboard setpoints and the heartbeat use a 10 Hz timer. PX4 must report a valid local position and a fresh ground indication before the node requests Offboard and arms. The launcher defaults to system time. If switching clocks, align the clock on all ROS nodes and review PX4 time sync before arming.

## Run with PX4 Gazebo SITL

Example dependencies: Ubuntu 24.04, ROS 2 Jazzy, matching Gazebo Harmonic and `ros-jazzy-ros-gz`, PX4-Autopilot v1.15.x, `px4_msgs` release/1.15, Micro XRCE-DDS Agent v2.4.x and colcon. These are the independently selected simulation interfaces. Check the PX4 build and message version together.

1. In this repository, source ROS, clone the matching message definitions and build.

   ```bash
   source /opt/ros/jazzy/setup.bash
   cd ros2_ws
   git clone -b release/1.15 https://github.com/PX4/px4_msgs.git src/px4_msgs
   colcon build --symlink-install
   source install/setup.bash
   ```

2. In separate terminals run `MicroXRCEAgent udp4 -p 8888` and, from the PX4 checkout, `make px4_sitl gz_x500`. Check DDS telemetry before launching the tracker. If `/fmu/out/vehicle_land_detected` is missing from the selected PX4 build, append this mapping under `publications` in `src/modules/uxrce_dds_client/dds_topics.yaml`, rebuild PX4 and restart SITL.

   ```yaml
     - topic: /fmu/out/vehicle_land_detected
       type: px4_msgs::msg::VehicleLandDetected
       rate_limit: 10.
   ```

   ```bash
   ros2 topic list | grep -E '^/fmu/out/(vehicle_local_position|vehicle_status|vehicle_land_detected)$'
   ```

3. With Gazebo running and the built ROS overlay sourced, spawn the rover and start the bridge. The x500 is assumed to launch at east/north (0, 0) and the rover at (3, 0) with yaw zero. If the world name differs, use the active Gazebo world name in place of `default`.

   ```bash
   ros2 run ros_gz_sim create -world default -name challenge_ugv -x 3 -y 0 \
     -file "$(ros2 pkg prefix --share uav_ugv_tracker)/models/ugv.sdf"
   ros2 run ros_gz_bridge parameter_bridge \
     '/ugv/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
     '/ugv/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
   ```

4. In separate sourced terminals, start the tracker and then the rover. Start the rover after takeoff if you want to see the initial SEARCH state. Stop both with Ctrl+C once the tracker reports DONE.

   ```bash
   ros2 launch uav_ugv_tracker tracker.launch.py hover_altitude:=5.0 tolerance:=2.0 csv_path:=tracking.csv
   ros2 run uav_ugv_tracker rover
   ```

   Changing rover route or dropout for the live demo example:

   ```bash
   ros2 run uav_ugv_tracker rover --ros-args \
     -p waypoints:="[5.0, 0.0, 5.0, 3.0, 8.0, 3.0]" \
     -p dropout_start:=8.0 -p dropout_duration:=4.0
   ```

The live CSV logs elapsed time, state, horizontal separation from the latest fresh measured UGV pose, freshness, armed state and landing state. Distance is blank during pose dropout. A separate Gazebo ground-truth feed would allow error estimation during dropout. The panel's CSV schema and route are still unknown. The supplied offline CSV is explicitly labeled and uses the kinematic model's ground-truth distance.

## With more time

I would add bounded velocity feed-forward with an estimator for the UGV's speed and heading. I would first compare it against the current position-only controller using the same route, noise and dropout schedule. The controller would still freeze its command when a sample expires.

References: [PX4 v1.15 offboard example](https://docs.px4.io/v1.15/en/ros2/offboard_control.html), [PX4 ROS 2 user guide](https://docs.px4.io/v1.15/en/ros2/user_guide.html), [Gazebo and ROS 2 bridge](https://gazebosim.org/docs/harmonic/ros2_integration/).
