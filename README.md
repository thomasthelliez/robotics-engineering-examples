# Robotics engineering examples

Small, inspectable examples by [Thomas THELLIEZ](https://thomasthelliez.com/), accompanying the robotics articles on [thomasthelliez.com/blog](https://thomasthelliez.com/blog/).

The examples expose assumptions, inputs, equations and failure cases. They are teaching artifacts: synthetic calculations and locally tested Python logic are distinguished from ROS integration procedures and physical experiments. No hardware validation is claimed.

| Example | What you can inspect or reproduce | Full explanation |
| --- | --- | --- |
| [Camera geometry](ros2-camera-calibration/README.txt) | Six known projections, optical-to-base transforms, and a deliberate principal-point error. No camera calibration fitting. | [ROS 2 calibration, TF2 and optical frames](https://thomasthelliez.com/blog/deep-dive-into-ros-2-camera-calibration-tf2-and-optical-frames/) |
| [ROS 2 architecture](ros2-architecture/README.txt) | A source, command guard and observer, explicit interface contracts, and stale-input scenarios. Policy checks run without ROS; the documented ROS 2 Jazzy procedure requires its own environment. | [ROS 2 architecture patterns](https://thomasthelliez.com/blog/ros-2-architecture-patterns-that-scale/) |
| [PID and MPC](pid-mpc/README.txt) | A shared synthetic plant and scenario, constrained commands, controller parameters, CSV output and solver diagnostics. | [PID vs MPC](https://thomasthelliez.com/blog/pid-vs-mpc-in-robotics-a-practical-guide-for-ai-engineers/) |
| [Balance](robot-balance/README.txt) | A one-dimensional constant-height capture-point calculation and the cost of delayed recovery. | [How legged robots stay balanced](https://thomasthelliez.com/blog/how-quadruped-and-humanoid-robots-stay-balanced/) |
| [Sensor fusion](sensor-fusion/README.txt) | A yaw-only IMU/encoder example comparing timestamp alignment with a deliberately incorrect update. | [Sensor fusion in robotics](https://thomasthelliez.com/blog/what-is-sensor-fusion-in-robotics/) |

## Start with one example

Clone or download this repository, then follow that example's README. Standalone numerical examples use the Python standard library. The ROS package has separate ROS 2 dependencies; installing them is unnecessary for the other examples.

For example:

```bash
python3 ros2-camera-calibration/camera_geometry_check.py --self-test
python3 ros2-camera-calibration/camera_geometry_check.py
```

Read `VALIDATION.json` for the actual checks performed for this release. Results from a synthetic fixture are not measurements of a camera, controller or robot. Re-running examples should preserve the stated assumptions; changing them creates a new experiment.

Run all five sets of local checks without installing ROS:

```bash
python3 verify_examples.py
```

## Reuse and attribution

Original code, fixtures, charts and documentation in this repository are available under the [MIT license](LICENSE). Linked third-party specifications and documentation remain with their original publishers and are not bundled here.

When referencing a result, include the example name, release tag or commit, parameters and linked article. Each example's README describes its scope and primary references. Use the article URL for the explanation and a commit-specific file URL when exact reproducibility matters.

The initial release is `v1.0.0` (3 December 2026). Changes to examples should include updated expected results and an explanation of changed assumptions.
