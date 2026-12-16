from __future__ import annotations

import json
import time
from typing import Optional, Tuple

from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from drone_nav.core.velocity import yaw_from_quaternion

MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
SENSOR_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)

Pose2D = Tuple[float, float, float]


def sim_now(node: Node) -> float:
    return node.get_clock().now().nanoseconds * 1e-9


def ap_name(prefix: str, name: str) -> str:
    return prefix.rstrip("/") + "/" + name.lstrip("/")


class PoseSource:
    def __init__(self, node: Node, map_frame: str, base_frame: str):
        self.node = node
        self.map_frame = map_frame
        self.base_frame = base_frame
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.last_ok_wall: Optional[float] = None

    def get(self) -> Optional[Pose2D]:
        try:
            tf = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time(),
                                              timeout=Duration(seconds=0.0))
        except Exception:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        self.last_ok_wall = sim_now(self.node)
        return t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)


class EventPublisher:
    def __init__(self, node: Node, topic: str = "/mission/events"):
        self.node = node
        self.pub = node.create_publisher(String, topic, 50)

    def emit(self, event: str, level: str = "info", **data):
        payload = {"t": time.time(), "node": self.node.get_name(), "event": event,
                   "level": level, "data": data}
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, default=float)
        self.pub.publish(msg)
        log = self.node.get_logger()
        text = f"[{event}] {json.dumps(data, ensure_ascii=False, default=float)}"
        if level == "error":
            log.error(text)
        elif level == "warn":
            log.warn(text)
        else:
            log.info(text)


def json_msg(data: dict) -> String:
    msg = String()
    msg.data = json.dumps(data, ensure_ascii=False, default=float)
    return msg


def parse_json(msg: String) -> dict:
    try:
        return json.loads(msg.data)
    except (ValueError, TypeError):
        return {}
