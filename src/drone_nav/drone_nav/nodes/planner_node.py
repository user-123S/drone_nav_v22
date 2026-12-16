from __future__ import annotations

import math
import time
from typing import List, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from std_msgs.msg import String

from drone_nav.core.grid import (CostMap, GridMap, build_costmap, mark_points,
                                 nearest_free_cell)
from drone_nav.core.obstacle import scan_to_world
from drone_nav.core.path_utils import (cells_to_points, count_transitions, count_turns,
                                       path_is_blocked, path_length, smooth_path)
from drone_nav.core.planners import create_planner
from drone_nav.nodes.ros_common import (MAP_QOS, SENSOR_QOS, EventPublisher, PoseSource, json_msg,
                                        parse_json, sim_now)


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner")
        p = self.declare_parameter
        self.algorithm = p("algorithm", "B").value
        neighbors = p("neighbors", 0).value
        heuristic = p("heuristic", "").value
        weight = p("weight", -1.0).value
        self.safety_margin = float(p("safety_margin", 0.7).value)
        self.occ_threshold = int(p("occupied_threshold", 50).value)
        self.allow_unknown = bool(p("allow_unknown", True).value)
        self.unknown_cost = float(p("unknown_cost", 3.0).value)
        self.smoothing = p("smoothing", "until_stable").value
        map_frame = p("map_frame", "map").value
        base_frame = p("base_frame", "base_link").value
        self.goal_snap_radius = float(p("goal_snap_radius", 0.35).value)
        check_period = float(p("blocked_check_period", 0.5).value)
        self.mark_scan = bool(p("mark_scan_on_replan", True).value)
        self.mark_range = float(p("mark_scan_range", 3.0).value)
        self.scan = None

        if self.safety_margin < 0.3:
            raise ValueError("Безпечний відступ не повинен бути меншим за 0,3 м")
        self.planner = create_planner(self.algorithm, neighbors, heuristic, weight)
        self.map_frame = map_frame
        self.pose = PoseSource(self, map_frame, base_frame)
        self.events = EventPublisher(self)

        self.grid: Optional[GridMap] = None
        self.costmap: Optional[CostMap] = None
        self.map_version = 0
        self.checked_version = 0
        self.goal: Optional[tuple] = None
        self.goal_id = -1
        self.plan_id = 0
        self.need_plan = False
        self.is_replan = False
        self.replan_reason = ""
        self.path_cells: List[tuple] = []
        self.request_time = 0.0
        self.next_try = 0.0

        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        self.create_subscription(String, "/mission/goal", self.on_goal, 10)
        self.create_subscription(String, "/planner/replan_request", self.on_replan, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR_QOS)
        self.path_pub = self.create_publisher(Path, "/planned_path", 10)
        self.stats_pub = self.create_publisher(String, "/planner/stats", 10)
        self.create_timer(0.1, self.tick)
        self.create_timer(check_period, self.check_blocked)
        self.events.emit("planner_ready", algorithm=self.planner.name,
                         neighbors=self.planner.neighbors,
                         heuristic=self.planner.heuristic_name, weight=self.planner.weight,
                         safety_margin=self.safety_margin, smoothing=self.smoothing)

    def on_map(self, msg: OccupancyGrid):
        info = msg.info
        try:
            self.grid = GridMap.from_flat(msg.data, info.width, info.height, info.resolution,
                                          info.origin.position.x, info.origin.position.y)
            self.costmap = build_costmap(self.grid, self.safety_margin, self.occ_threshold,
                                         self.allow_unknown, self.unknown_cost)
            self.map_version += 1
        except ValueError as exc:
            self.events.emit("map_invalid", level="warn", error=str(exc))

    def on_scan(self, msg: LaserScan):
        self.scan = msg

    def on_goal(self, msg: String):
        data = parse_json(msg)
        if "x" not in data or "y" not in data:
            self.events.emit("goal_invalid", level="warn", raw=msg.data)
            return
        self.goal = (float(data["x"]), float(data["y"]))
        self.goal_id = int(data.get("id", -1))
        self.path_cells = []
        self._request(replan=False, reason="new_goal")

    def on_replan(self, msg: String):
        if self.goal is not None:
            self._request(replan=True, reason=msg.data or "request")

    def _request(self, replan: bool, reason: str):
        self.need_plan = True
        self.is_replan = replan
        self.replan_reason = reason
        self.request_time = time.perf_counter()
        if replan:
            self.publish_path([], cancel=True)

    def tick(self):
        if not self.need_plan or self.costmap is None or self.goal is None:
            return
        if sim_now(self) < self.next_try:
            return
        pose = self.pose.get()
        if pose is None:
            return
        self.need_plan = False
        self.plan_from(pose)

    def plan_from(self, pose):
        grid, cm = self.grid, self.costmap
        t0 = time.perf_counter()
        if self.is_replan and self.mark_scan and self.scan is not None:
            sc = self.scan
            pts = scan_to_world(sc.ranges, sc.angle_min, sc.angle_increment, pose[0], pose[1],
                                pose[2], sc.range_min, min(sc.range_max, self.mark_range))
            grid = mark_points(grid, pts)
            cm = build_costmap(grid, self.safety_margin, self.occ_threshold,
                               self.allow_unknown, self.unknown_cost)
        start = nearest_free_cell(cm, grid.world_to_cell(pose[0], pose[1]))
        goal_cell = grid.world_to_cell(*self.goal)
        snap = max(1, int(math.ceil(self.goal_snap_radius / grid.resolution)))
        goal_free = nearest_free_cell(cm, goal_cell, max_radius=snap)
        stats = {"plan_id": self.plan_id + 1, "goal_id": self.goal_id,
                 "replan": self.is_replan, "reason": self.replan_reason,
                 "algorithm": self.planner.name, "found": False}
        if start is None or goal_free is None:
            stats.update(message="старт або ціль у зоні перешкод", expanded=0,
                         time_ms=(time.perf_counter() - t0) * 1000)
            return self.fail(stats)
        result = self.planner.plan(cm, start, goal_free)
        if not result.found:
            stats.update(message=result.message, expanded=result.expanded,
                         time_ms=(time.perf_counter() - t0) * 1000)
            return self.fail(stats)

        straight, diagonal = count_transitions(result.cells)
        cells = smooth_path(cm, result.cells, self.smoothing)
        points = cells_to_points(grid, cells)
        points[0] = (pose[0], pose[1])
        points[-1] = self.goal
        if goal_free != goal_cell:
            stats["goal_snapped"] = True
        self.plan_id += 1
        self.path_cells = cells
        self.checked_version = self.map_version
        self.publish_path(points)
        stats.update(found=True, plan_id=self.plan_id, expanded=result.expanded,
                     time_ms=(time.perf_counter() - t0) * 1000,
                     length_m=path_length(points), straight=straight, diagonal=diagonal,
                     turns=count_turns(points), raw_cells=len(result.cells),
                     points=len(points), cost=result.cost,
                     path=[[round(px, 3), round(py, 3)] for px, py in points])
        self.stats_pub.publish(json_msg(stats))
        self.events.emit("path_planned", **stats)

    def fail(self, stats):
        self.path_cells = []
        self.publish_path([], cancel=True)
        self.stats_pub.publish(json_msg(stats))
        self.events.emit("plan_failed", level="warn", **stats)
        self.need_plan = True
        self.next_try = sim_now(self) + 0.5

    def publish_path(self, points, cancel: bool = False):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        for x, y in points:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def check_blocked(self):
        if not self.path_cells or self.costmap is None or self.need_plan:
            return
        if self.map_version == self.checked_version:
            return
        self.checked_version = self.map_version
        pose = self.pose.get()
        if pose is None:
            return
        here = self.grid.world_to_cell(pose[0], pose[1])
        idx = min(range(len(self.path_cells)),
                  key=lambda i: (self.path_cells[i][0] - here[0]) ** 2 +
                                (self.path_cells[i][1] - here[1]) ** 2)
        remaining = list(self.path_cells[idx + 1:])
        if remaining and path_is_blocked(self.costmap, remaining):
            self.events.emit("path_blocked_on_map", level="warn", plan_id=self.plan_id)
            self._request(replan=True, reason="map_changed")


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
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
