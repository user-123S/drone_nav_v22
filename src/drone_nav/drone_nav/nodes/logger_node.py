from __future__ import annotations

import csv
import json
import os
from datetime import datetime

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from drone_nav.core.metrics import MetricsCollector, append_csv
from drone_nav.core.obstacle import min_valid_range
from drone_nav.nodes.ros_common import SENSOR_QOS, PoseSource, parse_json, sim_now


class LoggerNode(Node):
    def __init__(self):
        super().__init__("logger")
        p = self.declare_parameter
        base_dir = os.path.expanduser(p("log_dir", "~/drone_nav_logs").value)
        self.experiment = p("experiment_name", "baseline").value
        self.csv_name = p("experiment_csv", "experiments.csv").value
        self.meta = {
            "experiment": self.experiment,
            "variant": int(p("variant", 22).value),
            "algorithm": p("algorithm", "B").value,
            "waypoint_tolerance": float(p("waypoint_tolerance", 0.20).value),
            "safety_margin": float(p("safety_margin", 0.7).value),
            "max_speed": float(p("max_speed", 0.7).value),
            "smoothing": p("smoothing", "until_stable").value,
        }
        rate = float(p("rate_hz", 10.0).value)
        self.pose = PoseSource(self, p("map_frame", "map").value,
                               p("base_frame", "base_link").value)

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.base_dir = base_dir
        self.run_dir = os.path.join(base_dir, f"{stamp}_{self.experiment}")
        os.makedirs(self.run_dir, exist_ok=True)
        self.events_f = open(os.path.join(self.run_dir, "events.jsonl"), "a", encoding="utf-8")
        self.traj_f = open(os.path.join(self.run_dir, "trajectory.csv"), "w", newline="",
                           encoding="utf-8")
        self.traj = csv.writer(self.traj_f)
        self.traj.writerow(["t", "x", "y", "yaw", "state", "min_range"])
        self.paths_f = open(os.path.join(self.run_dir, "paths.jsonl"), "a", encoding="utf-8")

        self.metrics = MetricsCollector()
        self.active = False
        self.finished = False
        self.state = ""
        self.last_min_range = None

        self.create_subscription(String, "/mission/events", self.on_event, 100)
        self.create_subscription(String, "/planner/stats", self.on_stats, 20)
        self.create_subscription(String, "/mission/state", self.on_state, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR_QOS)
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f"Журнал: {self.run_dir}")

    def on_event(self, msg: String):
        self.events_f.write(msg.data + "\n")
        self.events_f.flush()
        ev = parse_json(msg)
        name, data = ev.get("event"), ev.get("data", {})
        if name == "mission_started":
            self.active = True
            self.metrics.start(sim_now(self))
        elif name == "waypoint_reached":
            self.metrics.add_waypoint(float(data.get("error", 0.0)))
        elif name == "path_planned":
            self.paths_f.write(json.dumps(data, ensure_ascii=False) + "\n")
            self.paths_f.flush()
        elif name == "mission_finished" and not self.finished:
            self.finish(bool(data.get("success")), data)

    def on_stats(self, msg: String):
        stats = parse_json(msg)
        if self.active:
            self.metrics.add_plan(stats)

    def on_state(self, msg: String):
        self.state = msg.data

    def on_scan(self, msg: LaserScan):
        r = min_valid_range(msg.ranges, msg.range_min, msg.range_max)
        self.last_min_range = r
        if self.active and self.state not in ("TAKEOFF", "LANDING", "DONE"):
            self.metrics.add_range(r)

    def tick(self):
        pose = self.pose.get()
        if pose is None or not self.active:
            return
        self.metrics.add_position(pose[0], pose[1])
        self.traj.writerow([round(sim_now(self), 3), round(pose[0], 4), round(pose[1], 4),
                            round(pose[2], 4), self.state, self.last_min_range])

    def finish(self, success: bool, data: dict):
        self.finished = True
        self.active = False
        self.metrics.stop(sim_now(self))
        row = self.metrics.summary(success, self.meta)
        row["finish_reason"] = data.get("reason", "")
        with open(os.path.join(self.run_dir, "summary.json"), "w", encoding="utf-8") as f:
            json.dump(row, f, ensure_ascii=False, indent=2)
        append_csv(os.path.join(self.base_dir, self.csv_name), row)
        self.get_logger().info("Підсумок місії: " + json.dumps(row, ensure_ascii=False))
        self.timer.cancel()
        self.create_timer(1.0, self.shutdown)

    def shutdown(self):
        self.close()
        raise SystemExit(0)

    def close(self):
        for f in (self.events_f, self.traj_f, self.paths_f):
            if not f.closed:
                f.close()


def main(args=None):
    rclpy.init(args=args)
    node = LoggerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
