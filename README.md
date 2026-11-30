# UAV–UGV Tracking Challenge

Task A is in [docs/uav_design.md](docs/uav_design.md). Task B is the [ROS 2 tracker package](ros2_ws/src/uav_ugv_tracker/README.md). [Debugging and verification notes](docs/debugging.md) describe the available Task C evidence. The deterministic [offline trace](docs/offline_validation.csv) and [demo video](docs/offline_demo.mp4) show the state machine executing against a kinematic model.

The AlfaisalX starter directory contained only `.gitkeep` when checked. The package targets an independently chosen ROS 2 Jazzy / PX4 v1.15 stack. The supplied trace and video come from the offline model. PX4/Gazebo execution, challenge-harness scoring and the original planted bugs remain unverified.

## Verify locally without ROS

```bash
PYTHONPATH=ros2_ws/src/uav_ugv_tracker python3 ros2_ws/src/uav_ugv_tracker/test/run_tests.py
python3 tools/offline_demo.py
# Optional. Requires matplotlib and ffmpeg.
python3 tools/offline_demo.py --video docs/offline_demo.mp4
```
