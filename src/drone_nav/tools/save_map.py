#!/usr/bin/env python3
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "map"
    rclpy.init()
    node = rclpy.create_node("map_saver")
    got = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(OccupancyGrid, "/map", lambda m: got.setdefault("m", m), qos)
    end = time.time() + 60
    while "m" not in got and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    if "m" not in got:
        print("Карту /map не отримано за 60 с")
        sys.exit(1)
    m = got["m"]
    grid = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
    np.savez(out + ".npz", grid=grid, ox=m.info.origin.position.x,
             oy=m.info.origin.position.y, res=m.info.resolution)
    print(f"Карту {m.info.width}x{m.info.height}, {m.info.resolution} м/клітина -> {out}.npz")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
