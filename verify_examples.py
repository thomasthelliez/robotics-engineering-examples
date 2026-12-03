#!/usr/bin/env python3
"""Run the original local checks; no ROS installation, network or hardware."""
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
CASES = [
    ('camera geometry', ['ros2-camera-calibration/camera_geometry_check.py', '--self-test'], None),
    ('capture point', ['robot-balance/capture_point_example.py', '--test'], None),
    ('sensor fusion', ['sensor-fusion/fusion_demo.py', '--self-test'], None),
    ('PID and MPC', ['pid-mpc/pid_mpc_demo.py', '--self-test'], None),
    ('ROS architecture policy and package structure', ['-m', 'unittest', 'discover', '-s',
      'ros2-architecture/ros2_architecture_demo/test', '-v'],
     'ros2-architecture/ros2_architecture_demo'),
]

def main():
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
    for label, args, package in CASES:
        local_env = dict(env)
        if package:
            local_env['PYTHONPATH'] = str(ROOT/package)
        print('\nChecking '+label, flush=True)
        subprocess.run([sys.executable, *args], cwd=ROOT, env=local_env, check=True)
    print('\nAll local checks passed. ROS runtime and hardware were not exercised.')

if __name__ == '__main__':
    main()
