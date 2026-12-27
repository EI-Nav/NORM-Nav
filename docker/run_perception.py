"""Task A1 with the real GroundingDINO + SAM 2 tracker on the simulated camera (see Dockerfile.perception)."""
import json
import math
import os
import subprocess
import sys
import tempfile

import run_task
import tasks
import world_tools


def main():
    """Run one trial under Xvfb (software OpenGL for the Gazebo camera) and check the detected box."""
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.environ.get('OUT_DIR', tempfile.gettempdir())
    subprocess.run(['xvfb-run', '-a', '-s', '-screen 0 1280x1024x24', sys.executable,
                    os.path.join(here, 'run_task.py'), 'A1', '--perception', '--out', out], check=False, timeout=1500)
    with open(os.path.join(out, 'A1_v0_with_perception.json'), encoding='utf-8') as handle:
        record = json.load(handle)
    x0, x1, y0, y1 = world_tools.rectangle(tasks.BLUE_CAR)
    box = record.get('boxes_map', {}).get('car')
    error = math.inf
    if box:
        centre = (box[0] + record['start'][0] + run_task.IMU_X, box[1] + record['start'][1])
        error = math.dist(centre, ((x0 + x1) / 2, (y0 + y1) / 2))
    print(f"[perception] frames {record.get('annotated_images')}, box centre error {error:.2f} m (<= 1.5), "
          f"trial success {record.get('success')}")
    passed = error <= 1.5 and bool(record.get('success'))
    print('[perception] RESULT:', 'PASS' if passed else 'FAIL')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
