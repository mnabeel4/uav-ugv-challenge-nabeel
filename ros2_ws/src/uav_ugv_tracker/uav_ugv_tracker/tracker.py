"""ROS 2 / PX4 v1.15 SITL adapter for the ENU mission state machine."""
import csv
from dataclasses import fields
from math import isfinite, nan
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    OffboardControlMode, TrajectorySetpoint, VehicleCommand,
    VehicleLandDetected, VehicleLocalPosition, VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from .mission import Config, Mission, State, Target, enu_ned, fresh, horizontal


class Tracker(Node):
    def __init__(self):
        super().__init__("uav_ugv_tracker")
        defaults = Config()
        self.config = Config(**{
            f.name: self.declare_parameter(f.name, getattr(defaults, f.name)).value
            for f in fields(defaults)
        })
        self.frame = self.declare_parameter("ugv_frame", "map").value
        self.system = self.declare_parameter("px4_system_id", 1).value
        self.prefix = self.declare_parameter("px4_prefix", "/fmu").value.rstrip("/")
        pose_topic = self.declare_parameter("ugv_pose_topic", "/ugv/pose").value
        goal_topic = self.declare_parameter("ugv_goal_topic", "/ugv/goal_reached").value
        path = Path(self.declare_parameter("csv_path", "tracking.csv").value)
        self.uav = self.ugv = self.status = self.mission = None
        self.position_at = self.status_at = self.land_at = float("-inf")
        self.landed = self.goal = False
        self.home = self.started = self.telemetry_start = None
        self.last_command = float("-inf")
        self.was_offboard = False
        self.log_closed = False
        self.pending_rows = []
        qos = QoSProfile(
            depth=5, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.heartbeat = self.create_publisher(
            OffboardControlMode, self.topic("in", "offboard_control_mode"), 10)
        self.setpoint = self.create_publisher(
            TrajectorySetpoint, self.topic("in", "trajectory_setpoint"), 10)
        self.commands = self.create_publisher(
            VehicleCommand, self.topic("in", "vehicle_command"), 10)
        self.create_subscription(
            VehicleLocalPosition, self.topic("out", "vehicle_local_position"),
            self.on_position, qos)
        self.create_subscription(
            VehicleStatus, self.topic("out", "vehicle_status"), self.on_status, qos)
        self.create_subscription(
            VehicleLandDetected, self.topic("out", "vehicle_land_detected"),
            self.on_land, qos)
        self.create_subscription(PoseStamped, pose_topic, self.on_pose, qos)
        self.create_subscription(Bool, goal_topic, lambda msg: setattr(self, "goal", msg.data), 10)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.log = path.open("w", newline="", encoding="utf-8")
        self.csv = csv.writer(self.log)
        self.csv.writerow(("time_s", "state", "distance_m", "ugv_pose_fresh", "armed", "landed"))
        self.create_timer(0.10, self.tick)
        self.create_timer(1.0, self.flush_log)

    def topic(self, direction, name):
        return f"{self.prefix}/{direction}/{name}"

    def seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_position(self, msg):
        self.position_at = self.seconds()
        xyz = (msg.x, msg.y, msg.z)
        self.uav = enu_ned(xyz) if msg.xy_valid and msg.z_valid and all(map(isfinite, xyz)) else None

    def on_status(self, msg):
        self.status_at = self.seconds()
        self.status = msg

    def on_land(self, msg):
        self.land_at = self.seconds()
        self.landed = msg.landed

    def on_pose(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        p = msg.pose.position
        xyz = (p.x, p.y, p.z)
        if (msg.header.frame_id == self.frame and stamp > 0
                and fresh(self.seconds(), stamp, self.config.stale_after)
                and all(map(isfinite, xyz)) and (self.ugv is None or stamp > self.ugv.stamp)):
            self.ugv = Target(xyz, stamp)

    def stream(self, position, timestamp):
        heartbeat = OffboardControlMode()
        heartbeat.timestamp = timestamp
        heartbeat.position = True
        self.heartbeat.publish(heartbeat)
        point = TrajectorySetpoint()
        point.timestamp = timestamp
        point.position = list(enu_ned(position))
        point.velocity = [nan] * 3
        point.acceleration = [nan] * 3
        point.jerk = [nan] * 3
        point.yaw = point.yawspeed = nan
        self.setpoint.publish(point)

    def command(self, timestamp, kind, p1=0., p2=0.):
        msg = VehicleCommand()
        msg.timestamp = timestamp
        msg.command, msg.param1, msg.param2 = kind, p1, p2
        if kind == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            msg.param4 = msg.param5 = msg.param6 = msg.param7 = nan
        msg.target_system, msg.target_component = self.system, 1
        msg.source_system, msg.source_component = 255, 191
        msg.from_external = True
        self.commands.publish(msg)

    def flush_log(self):
        if not self.log_closed and self.pending_rows:
            self.csv.writerows(self.pending_rows)
            self.pending_rows.clear()
            self.log.flush()

    def tick(self):
        now = self.seconds()
        if (self.uav is None or self.status is None
                or not fresh(now, self.position_at, 1.0)
                or not fresh(now, self.status_at, 2.0)):
            self.telemetry_start = None
            return
        if self.mission is not None and self.mission.state is State.DONE:
            return
        stamp = self.get_clock().now().nanoseconds // 1000
        armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        auto_land = self.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
        landed = self.landed and fresh(now, self.land_at, 2.0)

        if self.mission is None:
            if self.home is None:
                if armed or not landed:
                    return
                self.home = self.uav
            if self.telemetry_start is None:
                self.telemetry_start = now
            self.stream(self.home, stamp)
            if armed and offboard:
                self.mission = Mission(self.home, self.config)
                self.started = now
                self.was_offboard = True
            elif now - self.telemetry_start >= 1.2 and now - self.last_command >= 1.0:
                self.last_command = now
                if not offboard:
                    self.command(stamp, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1., 6.)
                elif not armed:
                    self.command(stamp, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.)
            return

        previous = self.mission.state
        if not offboard and previous is not State.LAND:
            if self.was_offboard:
                self.get_logger().warning("Offboard mode exited. PX4 controls the vehicle.")
            self.was_offboard = False
            return
        self.was_offboard = offboard
        result = self.mission.step(now, self.uav, self.ugv, self.goal, landed, armed)
        state = self.mission.state
        if state is not previous:
            self.get_logger().info(f"{previous.value} -> {state.value}")
        if result.position is not None and offboard:
            self.stream(result.position, stamp)
        if result.request_land and now - self.last_command >= 1.0:
            if offboard and armed:
                self.command(stamp, VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.last_command = now
            elif auto_land and armed and landed:
                self.command(stamp, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM)
                self.last_command = now
        valid = self.ugv is not None and fresh(now, self.ugv.stamp, self.config.stale_after)
        distance = f"{horizontal(self.uav, self.ugv.position):.4f}" if valid else ""
        self.pending_rows.append((f"{now - self.started:.3f}", state.value, distance,
                                  int(valid), int(armed), int(landed)))
        if state is State.DONE:
            self.flush_log()

    def destroy_node(self):
        self.flush_log()
        self.log_closed = True
        self.log.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Tracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
