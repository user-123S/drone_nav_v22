from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from drone_nav.core.obstacle import min_valid_range
from drone_nav.nodes.ros_common import (MAP_QOS, SENSOR_QOS, EventPublisher, PoseSource,
                                        json_msg, sim_now)


class SafetyMonitorNode(Node):
    def __init__(self):
        super().__init__("safety_monitor")
        p = self.declare_parameter
        self.data_timeout = float(p("data_timeout", 1.5).value)
        self.map_timeout = float(p("map_timeout", 10.0).value)
        self.critical_distance = float(p("critical_distance", 0.35).value)
        self.critical_hold = float(p("critical_hold", 3.0).value)
        rate = float(p("rate_hz", 10.0).value)
        self.pose = PoseSource(self, p("map_frame", "map").value,
                               p("base_frame", "base_link").value)
        self.events = EventPublisher(self)

        self.last_scan: Optional[float] = None
        self.last_map: Optional[float] = None
        self.min_range: Optional[float] = None
        self.critical_since: Optional[float] = None
        self.prev_alarm = ""

        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR_QOS)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        self.pub = self.create_publisher(String, "/safety/status", 10)
        self.create_timer(1.0 / rate, self.tick)

    def on_scan(self, msg: LaserScan):
        self.last_scan = sim_now(self)
        self.min_range = min_valid_range(msg.ranges, msg.range_min, msg.range_max)

    def on_map(self, _msg: OccupancyGrid):
        self.last_map = sim_now(self)

    def tick(self):
        now = sim_now(self)
        pose_ok = self.pose.get() is not None
        ages = {
            "scan": None if self.last_scan is None else now - self.last_scan,
            "map": None if self.last_map is None else now - self.last_map,
            "pose": None if self.pose.last_ok_wall is None else now - self.pose.last_ok_wall,
        }
        limits = {"scan": self.data_timeout, "map": self.map_timeout, "pose": self.data_timeout}
        missing = [k for k, age in ages.items() if age is None]
        stale = [k for k, age in ages.items() if age is not None and age > limits[k]]
        sensors_ok = not missing and not stale and pose_ok

        alarm = ""
        if stale:
            alarm = "data_timeout:" + ",".join(stale)
        critical = self.min_range is not None and self.min_range < self.critical_distance
        if critical:
            self.critical_since = self.critical_since or now
            if now - self.critical_since >= self.critical_hold:
                alarm = alarm or "critical_distance"
        else:
            self.critical_since = None

        if alarm != self.prev_alarm:
            if alarm:
                self.events.emit("safety_alarm", level="error", alarm=alarm,
                                 min_range=self.min_range)
            else:
                self.events.emit("safety_clear")
            self.prev_alarm = alarm

        self.pub.publish(json_msg({
            "sensors_ok": sensors_ok, "missing": missing, "stale": stale,
            "min_range": None if self.min_range is None else round(self.min_range, 3),
            "critical": critical, "alarm": alarm}))


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
