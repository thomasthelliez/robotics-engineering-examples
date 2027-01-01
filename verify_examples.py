#!/usr/bin/env python3
"""Run local checks without ROS, network access or hardware."""
import argparse
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
CASES = [
    ('camera geometry', ['ros2-camera-calibration/camera_geometry_check.py', '--self-test'], None),
    ('capture point', ['robot-balance/capture_point_example.py', '--test'], None),
    ('sensor fusion', ['sensor-fusion/fusion_demo.py', '--self-test'], None),
    ('encoder delay sweep', ['sensor-fusion/test_delay_sweep.py'], None),
    ('PID and MPC', ['pid-mpc/pid_mpc_demo.py', '--self-test'], None),
    ('ROS architecture policy and package structure', ['-m', 'unittest', 'discover', '-s',
      'ros2-architecture/ros2_architecture_demo/test', '-v'],
     'ros2-architecture/ros2_architecture_demo'),
    ('Jetson UART fixtures', ['jetson-uart-diagnostics/test_uart_diagnostics.py'], None),
    ('Isaac ROS archived-profile fixtures', ['isaac-ros-compatibility/test_isaac_inventory.py'], None),
]

NUMPY_EXAMPLES = [
    ('hand-eye-validation', 'hand_eye_check.py'),
    ('imu-lever-arm', 'imu_lever_arm.py'),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stdlib-only', action='store_true',
                        help='Skip the two examples that require NumPy.')
    options = parser.parse_args()
    if not __debug__:
        parser.error('Run without -O or PYTHONOPTIMIZE. Some examples use assertions.')
    if not options.stdlib_only and importlib.util.find_spec('numpy') is None:
        parser.error('Install NumPy as described in README.md or pass --stdlib-only.')

    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
    for label, args, package in CASES:
        local_env = dict(env)
        if package:
            local_env['PYTHONPATH'] = str(ROOT/package)
        print('\nChecking '+label, flush=True)
        subprocess.run([sys.executable, *args], cwd=ROOT, env=local_env, check=True)

    # test_receiver.py writes a report next to itself. Keep the checkout clean.
    print('\nChecking bounded UART packet recovery', flush=True)
    with tempfile.TemporaryDirectory() as work:
        for script in ('receiver.py', 'test_receiver.py'):
            shutil.copyfile(ROOT / 'uart-packet-recovery' / script, Path(work) / script)
            subprocess.run([sys.executable, script], cwd=work, env=env, check=True)

    if options.stdlib_only:
        print('\nSkipped hand-eye validation and IMU lever-arm checks (--stdlib-only).')
    else:
        for folder, script in NUMPY_EXAMPLES:
            print('\nChecking ' + folder, flush=True)
            for arg in ('--test', 'example.json'):
                subprocess.run([sys.executable, script, arg], cwd=ROOT / folder,
                               env=env, check=True)

    print('\nAll selected checks passed. ROS runtime and hardware were not exercised.')

if __name__ == '__main__':
    main()
