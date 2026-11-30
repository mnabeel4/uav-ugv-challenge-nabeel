"""Drive an independently spawned Gazebo rover and emulate noisy UGV GPS."""
from math import atan2, cos, hypot, sin
from random import Random

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool


class Rover(Node):
    def __init__(self):
        super().__init__("challenge_ugv")
        east = self.declare_parameter("spawn_east", 3.0).value
        north = self.declare_parameter("spawn_north", 0.0).value
        self.origin = (east, north)
        self.frame = self.declare_parameter("frame", "map").value
        route = self.declare_parameter("waypoints", [5., 0., 5., 4., 8., 4.]).value
        if len(route) < 2 or len(route) % 2:
            raise ValueError("waypoints requires east/north pairs")
        self.route = list(zip(route[::2], route[1::2]))
        self.speed = self.declare_parameter("speed", 0.55).value
        self.noise = self.declare_parameter("position_noise", 0.06).value
        self.drop_from = self.declare_parameter("dropout_start", 8.0).value
        self.drop_for = self.declare_parameter("dropout_duration", 3.5).value
        self.random = Random(7)
        self.odom = self.odom_base = self.start = None
        self.index = 0
        self.create_subscription(Odometry, "/ugv/odom", self.on_odom, qos_profile_sensor_data)
        self.vel = self.create_publisher(Twist, "/ugv/cmd_vel", 10)
        self.pose = self.create_publisher(PoseStamped, "/ugv/pose", qos_profile_sensor_data)
        self.goal = self.create_publisher(Bool, "/ugv/goal_reached", 10)
        self.create_timer(0.2, self.tick)

    def on_odom(self, msg):
        self.odom = msg.pose.pose
        if self.odom_base is None:
            p = self.odom.position
            self.odom_base = (p.x, p.y)

    def tick(self):
        if self.odom is None:
            return
        now = self.get_clock().now()
        if self.start is None:
            self.start = now
        elapsed = (now - self.start).nanoseconds / 1e9
        p, q = self.odom.position, self.odom.orientation
        east = self.origin[0] + p.x - self.odom_base[0]
        north = self.origin[1] + p.y - self.odom_base[1]
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        command = Twist()
        if self.index < len(self.route):
            x, y = self.route[self.index]
            distance = hypot(x - east, y - north)
            if distance < 0.22:
                self.index += 1
            elif elapsed >= 3:
                error = atan2(y - north, x - east) - yaw
                error = atan2(sin(error), cos(error))
                command.angular.z = max(-1., min(1., 1.8 * error))
                if abs(error) < 0.5:
                    command.linear.x = min(self.speed, distance) * cos(error)
        self.vel.publish(command)
        self.goal.publish(Bool(data=self.index == len(self.route)))
        if not self.drop_from <= elapsed < self.drop_from + self.drop_for:
            pose = PoseStamped()
            pose.header.stamp, pose.header.frame_id = now.to_msg(), self.frame
            # Goal reports are stable so noise does not move the declared touchdown target.
            noise = self.noise if self.index < len(self.route) else 0.
            pose.pose.position.x = east + self.random.gauss(0, noise)
            pose.pose.position.y = north + self.random.gauss(0, noise)
            pose.pose.orientation = q
            self.pose.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = Rover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
