# Task C · Debugging and verification

## Availability

The AlfaisalX starter folder at commit `482a419` contained only `.gitkeep`. The requested broken tracker was unavailable. The following checks address the failure modes named in the brief against this submission's implementation. They do not establish that any specific bug was present in the missing tracker.

| Failure mode | Cause | Fix in this tracker | Verification |
|---|---|---|---|
| NED/ENU axes disagree | Applying a ROS east/north pose directly to a north/east PX4 setpoint mirrors the command across the diagonal. | Keep mission positions in ENU and convert at the PX4 boundary in both directions. | Unit test checks ENU (4, 2, 5) maps to NED (2, 4, −5) and round-trips. |
| Altitude sign is reversed | ENU up is positive. PX4's NED down axis is positive. | Form the hover and descent setpoints in ENU and negate the vertical coordinate in the conversion. | Unit tests verify launch-height-relative climb, assist descent and the negative PX4 altitude mapping. |
| A stale pose still steers the UAV | Checking arrival alone can treat an old or replayed sample as current. | Compare the source stamp with the active ROS clock and reject older, future or out-of-order samples. Freeze the setpoint during HOLD and switch to SEARCH if the timeout persists. | Unit tests cover the 1 s boundary, HOLD to SEARCH, recovery from HOLD, recovery from SEARCH and dropout during assist. |
| PX4 telemetry is absent despite a matching topic name | A reliable ROS subscriber may not match a best-effort publisher. | Use best-effort, volatile subscription QoS for PX4 telemetry and for the measured UGV pose. | Adapter configuration reviewed against the PX4 ROS 2 guide. DDS verification requires a live bridge. Run `ros2 topic info /fmu/out/vehicle_local_position --verbose` and confirm both endpoint policies and receipt of samples. |

## Offline results

Seven deterministic mission tests passed. The model reproduced takeoff, search, tracking, dropout hold, search, reacquisition, assist, landing and disarm. The offline run measured mean TRACK separation of 0.600 m and first acquisition within 2 m at 7.4 s. It returned to TRACK on the first tick with a recovered sample and ended disarmed at 1.000 m horizontally from the UGV.

The local checks used a kinematic motion model. The PX4/DDS transport, Gazebo vehicle dynamics and panel evaluation harness were unavailable here. The resulting CSV and video are offline evidence.
