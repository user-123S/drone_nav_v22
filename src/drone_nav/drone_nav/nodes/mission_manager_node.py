from __future__ import annotations

import time
from typing import Callable, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff

from drone_nav.core.mission import WaypointTracker, compute_targets, load_route
from drone_nav.core.state_machine import MissionState as S
from drone_nav.core.state_machine import StateMachine
from drone_nav.nodes.ros_common import (SENSOR_QOS, EventPublisher, PoseSource, ap_name,
                                        json_msg, parse_json, sim_now)

try:
    from ardupilot_msgs.msg import Status as ApStatus
except ImportError:
    ApStatus = None

try:
    from geographic_msgs.msg import GeoPointStamped
except ImportError:
    GeoPointStamped = None

AIRBORNE = {S.TAKEOFF, S.PLANNING, S.FOLLOWING, S.BLOCKED, S.HOLD}


class ServiceCall:
    def __init__(self, node: Node, client, make_request: Callable, ok: Callable,
                 timeout: float, retries: int, name: str):
        self.node, self.client, self.make_request, self.ok = node, client, make_request, ok
        self.timeout, self.retries, self.name = timeout, retries, name
        self.future = None
        self.sent_at = 0.0
        self.attempts = 0

    def step(self) -> Optional[bool]:
        now = sim_now(self.node)
        if self.future is None:
            if self.attempts >= self.retries:
                return False
            if not self.client.service_is_ready():
                if now - self.sent_at > self.timeout:
                    self.attempts += 1
                    self.sent_at = now
                return None
            self.attempts += 1
            self.sent_at = now
            self.future = self.client.call_async(self.make_request())
            return None
        if self.future.done():
            res = self.future.result()
            self.future = None
            if res is not None and self.ok(res):
                return True
            self.node.get_logger().warn(f"{self.name}: відмова (спроба {self.attempts})")
            return None if self.attempts < self.retries else False
        if now - self.sent_at > self.timeout:
            self.future.cancel()
            self.future = None
            self.node.get_logger().warn(f"{self.name}: тайм-аут (спроба {self.attempts})")
            return None if self.attempts < self.retries else False
        return None


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__("mission_manager")
        p = self.declare_parameter
        self.variant = int(p("variant", 22).value)
        self.route = load_route(list(p("route_dx", [5.8, 8.2, 7.0, 5.2, 4.0]).value),
                                list(p("route_dy", [1.4, 0.5, -0.4, -1.1, -0.1]).value))
        self.route_code = p("route_code", "R08").value
        self.sign = float(p("target_sign", -1.0).value)
        self.alt = float(p("takeoff_altitude", 1.5).value)
        self.tolerance = float(p("waypoint_tolerance", 0.20).value)
        self.hold_time = float(p("hold_time", 0.5).value)
        self.guided_mode = int(p("guided_mode", 4).value)
        self.land_mode = int(p("land_mode", 9).value)
        self.srv_timeout = float(p("service_timeout", 5.0).value)
        self.srv_retries = int(p("service_retries", 3).value)
        self.t_ready = float(p("ready_timeout", 60.0).value)
        self.t_takeoff = float(p("takeoff_timeout", 40.0).value)
        self.t_plan = float(p("plan_timeout", 5.0).value)
        self.t_replan = float(p("replan_timeout", 10.0).value)
        self.t_segment = float(p("segment_timeout", 90.0).value)
        self.t_mission = float(p("mission_timeout", 600.0).value)
        use_status = bool(p("use_ap_status", True).value)
        rate = float(p("rate_hz", 10.0).value)
        self.map_frame = p("map_frame", "map").value
        ap = p("ap_prefix", "/ap/v1").value

        self.pose = PoseSource(self, self.map_frame, p("base_frame", "base_link").value)
        self.events = EventPublisher(self)
        self.sm = StateMachine()
        self.state_since = sim_now(self)
        self.mission_start: Optional[float] = None
        self.tracker: Optional[WaypointTracker] = None
        self.call: Optional[ServiceCall] = None
        self.safety = {}
        self.follower = {}
        self.last_plan = {}
        self.goal_id = 0
        self.altitude: Optional[float] = None
        self.armed: Optional[bool] = None
        self.was_armed = False
        self.success = False
        self.finish_reason = ""
        self.blocked_plan = None
        self.plan_id_used = None
        self.takeoff_ok = False
        self.land_cmd_ok = False

        self.cli_mode = self.create_client(ModeSwitch, ap_name(ap, "mode_switch"))
        self.cli_arm = self.create_client(ArmMotors, ap_name(ap, "arm_motors"))
        self.cli_takeoff = self.create_client(Takeoff, ap_name(ap, "experimental/takeoff"))
        self.cli_prearm = self.create_client(Trigger, ap_name(ap, "prearm_check"))

        self.goal_pub = self.create_publisher(String, "/mission/goal", 10)
        self.goal_pose_pub = self.create_publisher(PoseStamped, "/mission/goal_pose", 10)
        self.enable_pub = self.create_publisher(Bool, "/follower/enable", 10)
        self.state_pub = self.create_publisher(String, "/mission/state", 10)
        self.create_subscription(String, "/safety/status", self.on_safety, 10)
        self.create_subscription(String, "/follower/status", self.on_follower, 10)
        self.create_subscription(String, "/planner/stats", self.on_plan, 10)
        self.create_subscription(PoseStamped, ap_name(ap, "pose/filtered"), self.on_ap_pose, SENSOR_QOS)
        if use_status and ApStatus is not None:
            self.create_subscription(ApStatus, ap_name(ap, "status"), self.on_ap_status, SENSOR_QOS)
        self.origin_set = not bool(p("wait_for_origin", True).value) or GeoPointStamped is None
        if not self.origin_set:
            self.create_subscription(GeoPointStamped, ap_name(ap, "gps_global_origin/filtered"),
                                     self.on_origin, SENSOR_QOS)
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.shutdown_at: Optional[float] = None
        self.events.emit("mission_config", variant=self.variant, route=self.route_code,
                         waypoints=len(self.route), target_sign=self.sign,
                         waypoint_tolerance=self.tolerance, takeoff_altitude=self.alt)

    def on_safety(self, msg):
        self.safety = parse_json(msg)

    def on_follower(self, msg):
        self.follower = parse_json(msg)

    def on_plan(self, msg):
        self.last_plan = parse_json(msg)

    def on_ap_pose(self, msg: PoseStamped):
        self.altitude = msg.pose.position.z

    def on_origin(self, msg):
        if not self.origin_set and (msg.position.latitude != 0.0 or
                                    msg.position.longitude != 0.0):
            self.origin_set = True
            self.events.emit("ekf_origin_set", lat=msg.position.latitude,
                             lon=msg.position.longitude)

    def on_ap_status(self, msg):
        armed = getattr(msg, "armed", None)
        if armed is not None:
            self.armed = bool(armed)
            self.was_armed = self.was_armed or self.armed

    def go(self, new: S, reason: str = "", **data):
        old = self.sm.state
        self.sm.transition(new, time.time(), reason)
        self.state_since = sim_now(self)
        self.call = None
        self.events.emit("state", old=old.value, new=new.value, reason=reason, **data)

    def in_state_for(self) -> float:
        return sim_now(self) - self.state_since

    def enable_follower(self, on: bool):
        self.enable_pub.publish(Bool(data=on))

    def publish_goal(self):
        x, y = self.tracker.current
        self.goal_id += 1
        self.goal_pub.publish(json_msg({"id": self.goal_id, "index": self.tracker.index,
                                        "x": x, "y": y}))
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = x, y
        ps.pose.orientation.w = 1.0
        self.goal_pose_pub.publish(ps)
        self.events.emit("goal_sent", index=self.tracker.index + 1, goal_id=self.goal_id,
                         x=round(x, 3), y=round(y, 3))

    def failsafe(self, reason: str, **data):
        if self.sm.state in (S.FAILSAFE, S.LANDING, S.DONE):
            return
        self.enable_follower(False)
        self.finish_reason = reason
        self.go(S.FAILSAFE, reason, **data)

    def start_call(self, client, req_factory, ok, name):
        self.call = ServiceCall(self, client, req_factory, ok, self.srv_timeout,
                                self.srv_retries, name)

    def mode_request(self, mode):
        def make():
            r = ModeSwitch.Request()
            r.mode = mode
            return r
        return make

    def tick(self):
        state = self.sm.state
        self.state_pub.publish(String(data=state.value))
        now = sim_now(self)
        if now <= 0.0:
            return
        if self.state_since <= 0.0:
            self.state_since = now
        if self.shutdown_at is not None:
            if sim_now(self) >= self.shutdown_at:
                self.timer.cancel()
                raise SystemExit(0)
            return

        if state in AIRBORNE:
            if self.safety.get("alarm"):
                return self.failsafe("safety_alarm", alarm=self.safety["alarm"])
            if self.armed is False and self.was_armed:
                return self.failsafe("unexpected_disarm")
            if self.mission_start and sim_now(self) - self.mission_start > self.t_mission:
                return self.failsafe("mission_timeout")

        handler = getattr(self, "st_" + state.value.lower())
        handler()

    def st_wait_ready(self):
        services = all(c.service_is_ready() for c in
                       (self.cli_mode, self.cli_arm, self.cli_takeoff))
        sensors = bool(self.safety.get("sensors_ok"))
        pose = self.pose.get() is not None and self.origin_set
        if services and sensors and pose:
            if self.cli_prearm.service_is_ready():
                if self.call is None:
                    self.start_call(self.cli_prearm, Trigger.Request,
                                    lambda r: r.success, "prearm_check")
                res = self.call.step()
                if res is None:
                    return self._ready_timeout(services, sensors, pose)
                if res is False:
                    self.call = None
                    return self._ready_timeout(services, sensors, pose)
            self.events.emit("system_ready")
            return self.go(S.SET_GUIDED, "ready")
        self._ready_timeout(services, sensors, pose)

    def _ready_timeout(self, services, sensors, pose):
        if self.in_state_for() > self.t_ready:
            self.failsafe("ready_timeout", services=services, sensors=sensors, pose=pose,
                          missing=self.safety.get("missing"))

    def st_set_guided(self):
        if self.call is None:
            self.start_call(self.cli_mode, self.mode_request(self.guided_mode),
                            lambda r: r.status, "mode GUIDED")
        res = self.call.step()
        if res is True:
            self.go(S.ARMING, "guided")
        elif res is False:
            self.failsafe("mode_switch_failed")

    def st_arming(self):
        if self.call is None:
            def make():
                r = ArmMotors.Request()
                r.arm = True
                return r
            self.start_call(self.cli_arm, make, lambda r: r.result, "arm")
        res = self.call.step()
        if res is True:
            self.was_armed = True
            self.mission_start = sim_now(self)
            self.events.emit("mission_started", waypoint_tolerance=self.tolerance)
            self.go(S.TAKEOFF, "armed")
        elif res is False:
            self.failsafe("arm_failed")

    def st_takeoff(self):
        if self.call is None:
            def make():
                r = Takeoff.Request()
                r.alt = self.alt
                return r
            self.start_call(self.cli_takeoff, make, lambda r: r.status, "takeoff")
            self.takeoff_ok = False
        if not self.takeoff_ok:
            res = self.call.step()
            if res is False:
                return self.failsafe("takeoff_failed")
            self.takeoff_ok = res is True
        reached = (self.altitude is not None and self.altitude >= 0.9 * self.alt) or \
                  (self.altitude is None and self.takeoff_ok and
                   self.in_state_for() > self.alt / 0.5 + 3.0)
        if self.takeoff_ok and reached:
            pose = self.pose.get()
            if pose is None:
                return
            x0, y0 = pose[0], pose[1]
            targets = compute_targets(x0, y0, self.route, self.sign)
            self.tracker = WaypointTracker(targets, self.tolerance, self.hold_time)
            self.events.emit("takeoff_done", altitude=self.altitude, x0=round(x0, 3),
                             y0=round(y0, 3),
                             targets=[[round(a, 3), round(b, 3)] for a, b in targets])
            self.go(S.PLANNING, "altitude_reached")
            self.publish_goal()
        elif self.in_state_for() > self.t_takeoff:
            self.failsafe("takeoff_timeout", altitude=self.altitude)

    def st_planning(self):
        plan = self.last_plan
        if plan.get("goal_id") == self.goal_id and plan.get("found"):
            self.plan_id_used = plan.get("plan_id")
            self.enable_follower(True)
            self.go(S.FOLLOWING, "path_ready", plan_id=plan.get("plan_id"))
        elif self.in_state_for() > self.t_plan:
            self.failsafe("no_path", goal_index=self.tracker.index + 1,
                          message=plan.get("message"))

    def st_following(self):
        pose = self.pose.get()
        if pose is None:
            return
        if self.tracker.update((pose[0], pose[1]), sim_now(self)):
            r = self.tracker.results[-1]
            self.enable_follower(False)
            self.events.emit("waypoint_reached", index=r.index + 1,
                             target=[round(v, 3) for v in r.target],
                             actual=[round(v, 3) for v in r.actual], error=round(r.error, 4),
                             tolerance=self.tolerance)
            return self.go(S.HOLD, "waypoint_reached")
        if self.follower.get("state") in ("BLOCKED", "NO_PATH"):
            self.blocked_plan = self.last_plan.get("plan_id")
            return self.go(S.BLOCKED, self.follower.get("state").lower())
        if self.in_state_for() > self.t_segment:
            self.failsafe("segment_timeout", goal_index=self.tracker.index + 1)

    def st_blocked(self):
        plan = self.last_plan
        new_plan = plan.get("found") and plan.get("plan_id") != self.blocked_plan
        if new_plan and self.follower.get("state") == "FOLLOWING":
            return self.go(S.FOLLOWING, "replanned", plan_id=plan.get("plan_id"))
        if self.follower.get("state") == "FOLLOWING" and self.in_state_for() > 1.0:
            return self.go(S.FOLLOWING, "corridor_clear")
        if self.in_state_for() > self.t_replan:
            self.failsafe("replan_timeout", message=plan.get("message"))

    def st_hold(self):
        if self.in_state_for() < 1.0:
            return
        if self.tracker.is_last:
            self.tracker.advance()
            self.success = True
            self.finish_reason = "all_waypoints_reached"
            return self.go(S.LANDING, "last_waypoint")
        self.tracker.advance()
        self.go(S.PLANNING, "next_waypoint")
        self.publish_goal()

    def st_failsafe(self):
        self.enable_follower(False)
        if self.was_armed and self.armed is not False:
            self.go(S.LANDING, "failsafe_land")
        else:
            self.finish()

    def st_landing(self):
        if self.call is None:
            self.start_call(self.cli_mode, self.mode_request(self.land_mode),
                            lambda r: r.status, "mode LAND")
            self.land_cmd_ok = False
        if not self.land_cmd_ok:
            res = self.call.step()
            if res is False:
                self.events.emit("land_command_failed", level="error")
                self.land_cmd_ok = True
            elif res is True:
                self.land_cmd_ok = True
                self.events.emit("land_command_sent")
        landed = self.armed is False or (
            self.altitude is not None and self.altitude < 0.15 and self.in_state_for() > 5.0)
        if landed or self.in_state_for() > 60.0:
            self.finish(landed=landed)

    def finish(self, landed: bool = True):
        if self.sm.state != S.DONE:
            self.go(S.DONE, self.finish_reason)
        success = self.success and not self.sm.failsafe_triggered and landed
        duration = None if self.mission_start is None else sim_now(self) - self.mission_start
        reached = 0 if self.tracker is None else len(self.tracker.results)
        self.events.emit("mission_finished", success=success, reason=self.finish_reason,
                         waypoints_reached=reached, mission_time_s=duration)
        self.enable_follower(False)
        self.shutdown_at = sim_now(self) + 2.0

    def st_done(self):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
