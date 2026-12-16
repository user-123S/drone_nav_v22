from __future__ import annotations

import math
from typing import List, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from drone_nav.core.obstacle import obstacle_on_path, sample_path_ahead, scan_to_world
from drone_nav.core.velocity import (FollowerParams, clamp_norm, compute_velocity,
                                     map_to_ap_command, world_to_body)
from drone_nav.nodes.ros_common import (SENSOR_QOS, EventPublisher, PoseSource, ap_name,
                                        json_msg, parse_json, sim_now)

IDLE, FOLLOWING, BLOCKED, NO_PATH = "IDLE", "FOLLOWING", "BLOCKED", "NO_PATH"


class PathFollowerNode(Node):
    def __init__(self):
        super().__init__("path_follower")
        p = self.declare_parameter
        self.params = FollowerParams(
            max_speed=float(p("max_speed", 0.7).value),
            min_speed=float(p("min_speed", 0.1).value),
            slowdown_radius=float(p("slowdown_radius", 1.0).value),
            lookahead=float(p("lookahead", 0.6).value))
        self.params.validate()
        if not 0.3 <= self.params.max_speed <= 1.0:
            raise ValueError("Гранична швидкість повинна бути в діапазоні 0,3…1,0 м/с")
        rate = float(p("rate_hz", 20.0).value)
        self.cmd_frame = p("cmd_frame", "map").value
        self.cmd_rotation = float(p("cmd_rotation_deg", 90.0).value)
        self.stop_distance = float(p("stop_distance", 0.8).value)
        self.clearance = float(p("path_clearance", 0.3).value)
        self.replan_cooldown = float(p("replan_cooldown", 2.0).value)
        map_frame = p("map_frame", "map").value
        base_frame = p("base_frame", "base_link").value

        self.pose = PoseSource(self, map_frame, base_frame)
        self.events = EventPublisher(self)
        self.enabled = False
        self.path: List[tuple] = []
        self.path_version = 0
        self.segment = 0
        self.state = IDLE
        self.scan: Optional[LaserScan] = None
        self.zero_until = 0.0
        self.last_replan_request = -1e9
        self.blocked_on_version = -1
        self.last_obstacle: Optional[float] = None

        self.create_subscription(Path, "/planned_path", self.on_path, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR_QOS)
        self.create_subscription(Bool, "/follower/enable", self.on_enable, 10)
        self.cmd_pub = self.create_publisher(
            TwistStamped, ap_name(self.declare_parameter("ap_prefix", "/ap/v1").value, "cmd_vel"), 10)
        self.status_pub = self.create_publisher(String, "/follower/status", 10)
        self.replan_pub = self.create_publisher(String, "/planner/replan_request", 10)
        self.create_subscription(String, "/mission/state", self.on_mission_state, 10)
        self.create_timer(1.0 / rate, self.tick)

    def on_path(self, msg: Path):
        self.path = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.path_version += 1
        self.segment = 0
        if not self.path:
            if self.enabled and self.state == FOLLOWING:
                self.set_state(NO_PATH)
        elif self.enabled and self.state in (NO_PATH, BLOCKED, IDLE):
            self.set_state(FOLLOWING)

    def on_scan(self, msg: LaserScan):
        self.scan = msg

    def on_enable(self, msg: Bool):
        if msg.data and not self.enabled:
            self.enabled = True
            self.set_state(FOLLOWING if self.path else NO_PATH)
        elif not msg.data and self.enabled:
            self.enabled = False
            self.path = []
            self.zero_until = sim_now(self) + 0.5
            self.set_state(IDLE)

    def on_mission_state(self, msg: String):
        if msg.data in ("DONE", "FAILSAFE", "LANDING") and self.enabled:
            self.enabled = False
            self.zero_until = sim_now(self) + 0.5
            self.set_state(IDLE)

    def set_state(self, new: str, **data):
        if new != self.state:
            self.state = new
            self.events.emit("follower_state", state=new, **data)

    def tick(self):
        now = sim_now(self)
        if not self.enabled:
            if now < self.zero_until:
                self.publish_cmd(0.0, 0.0)
            self.publish_status()
            return
        pose = self.pose.get()
        if pose is None or not self.path or self.state == NO_PATH:
            self.publish_cmd(0.0, 0.0)
            self.publish_status()
            return

        x, y, yaw = pose
        vx, vy, self.segment = compute_velocity((x, y), self.path, self.path[-1],
                                                self.params, self.segment)
        vx, vy = clamp_norm(vx, vy, self.params.max_speed)

        obstacle = self.check_path_ahead(x, y, yaw)
        self.last_obstacle = obstacle
        if obstacle is not None:
            if self.state != BLOCKED:
                self.set_state(BLOCKED, distance=round(obstacle, 3))
                self.events.emit("obstacle_stop", level="warn", distance=round(obstacle, 3),
                                 x=round(x, 3), y=round(y, 3))
            self.blocked_on_version = self.path_version
            if now - self.last_replan_request >= self.replan_cooldown:
                self.last_replan_request = now
                self.replan_pub.publish(String(data="lidar_obstacle"))
            vx = vy = 0.0
        elif self.state == BLOCKED and self.path_version != self.blocked_on_version:
            self.set_state(FOLLOWING)
        elif self.state == BLOCKED:
            vx = vy = 0.0
        self.publish_cmd(vx, vy, yaw)
        self.publish_status()

    def check_path_ahead(self, x: float, y: float, yaw: float) -> Optional[float]:
        if self.scan is None:
            return None
        sc = self.scan
        pts = scan_to_world(sc.ranges, sc.angle_min, sc.angle_increment, x, y, yaw,
                            sc.range_min, sc.range_max)
        samples = sample_path_ahead(self.path, (x, y), self.segment, self.stop_distance)
        return obstacle_on_path(pts, samples, self.clearance, min_ahead=0.05)

    def publish_cmd(self, vx: float, vy: float, yaw: float = 0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.cmd_frame == "base_link":
            vx, vy = world_to_body(vx, vy, yaw)
        else:
            vx, vy = map_to_ap_command(vx, vy, self.cmd_rotation)
        msg.header.frame_id = self.cmd_frame
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = 0.0
        self.cmd_pub.publish(msg)

    def publish_status(self):
        self.status_pub.publish(json_msg({
            "state": self.state, "enabled": self.enabled, "path_version": self.path_version,
            "segment": self.segment, "points": len(self.path),
            "obstacle": None if self.last_obstacle is None else round(self.last_obstacle, 3)}))


def main(args=None):
    rclpy.init(args=args)
    node = PathFollowerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.publish_cmd(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
