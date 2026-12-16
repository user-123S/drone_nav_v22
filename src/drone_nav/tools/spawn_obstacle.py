#!/usr/bin/env python3
import argparse
import shutil
import subprocess
import sys
import time

SDF = """<?xml version='1.0'?>
<sdf version='1.9'>
  <model name='{name}'>
    <static>true</static>
    <pose>{x} {y} {z} 0 0 0</pose>
    <link name='link'>
      <collision name='collision'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
      <visual name='visual'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


def gz_service(world: str, service: str, reqtype: str, req: str) -> bool:
    cmd = ["gz", "service", "-s", f"/world/{world}/{service}", "--reqtype", reqtype,
           "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req]
    res = subprocess.run(cmd, capture_output=True, text=True)
    print(res.stdout.strip() or res.stderr.strip())
    return res.returncode == 0 and "true" in res.stdout


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--x", type=float, default=0.0)
    ap.add_argument("--y", type=float, default=0.0)
    ap.add_argument("--origin-x", type=float, default=8.2,
                    help="положення спавну дрона у світі (якщо x, y задано в системі карти)")
    ap.add_argument("--origin-y", type=float, default=1.4)
    ap.add_argument("--size", type=float, nargs=3, default=[0.4, 0.4, 3.0],
                    metavar=("SX", "SY", "SZ"))
    ap.add_argument("--name", default="dyn_obstacle")
    ap.add_argument("--world", default="maze")
    ap.add_argument("--delay", type=float, default=0.0, help="затримка перед створенням, с")
    ap.add_argument("--remove", action="store_true")
    a = ap.parse_args()

    if shutil.which("gz") is None:
        sys.exit("Команда gz не знайдена: запустіть у середовищі з Gazebo Sim")
    if a.remove:
        ok = gz_service(a.world, "remove", "gz.msgs.Entity", f'name: "{a.name}" type: MODEL')
        sys.exit(0 if ok else 1)
    if a.delay > 0:
        print(f"Очікування {a.delay} с...")
        time.sleep(a.delay)
    x, y = a.x + a.origin_x, a.y + a.origin_y
    sdf = SDF.format(name=a.name, x=x, y=y, z=a.size[2] / 2, sx=a.size[0], sy=a.size[1],
                     sz=a.size[2])
    sdf_escaped = sdf.replace("\\", "\\\\").replace('"', '\\"').replace("\n", " ")
    ok = gz_service(a.world, "create", "gz.msgs.EntityFactory", f'sdf: "{sdf_escaped}"')
    print(f"Перешкоду '{a.name}' {'створено' if ok else 'НЕ створено'} у ({x:.2f}; {y:.2f})")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
