#!/usr/bin/env python3
import argparse
import os
import sys
import time

from pymavlink import mavutil

DEFAULT_PARM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config",
                            "ardupilot_slam.parm")


def read_parm(path):
    params = []
    for line in open(path, encoding="utf-8"):
        line = line.split("#", 1)[0].strip()
        if line:
            name, value = line.replace(",", " ").split()[:2]
            params.append((name, float(value)))
    return params


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--master", default="udp:127.0.0.1:14550")
    ap.add_argument("--file", default=DEFAULT_PARM)
    ap.add_argument("--no-reboot", action="store_true")
    a = ap.parse_args()

    print(f"Підключення до {a.master} ...")
    m = mavutil.mavlink_connection(a.master)
    if m.wait_heartbeat(timeout=30) is None:
        sys.exit("Немає зв'язку з ArduPilot (чи запущена симуляція?)")
    ok = True
    for name, value in read_parm(a.file):
        for _ in range(3):
            m.mav.param_set_send(m.target_system, m.target_component, name.encode(), value,
                                 mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
            if msg and msg.param_id.strip("\x00") == name:
                print(f"  {name} = {msg.param_value:g}")
                break
        else:
            print(f"  {name}: НЕ підтверджено")
            ok = False
    if not a.no_reboot:
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
                                0, 1, 0, 0, 0, 0, 0, 0)
        print("Перезавантаження ArduPilot... зачекайте ~15 с")
        time.sleep(2)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
