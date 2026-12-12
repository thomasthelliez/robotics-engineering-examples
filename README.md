# Robotics engineering examples

Ten reproducible examples by [Thomas Thelliez](https://thomasthelliez.com/), with source files, worked inputs and tests. Use them to check a calculation, study a failure mode or reproduce a chart from the [robotics articles](https://thomasthelliez.com/blog/).

## Try a model in your browser

Each simulator opens with the same numerical example as the corresponding Python script. Adjust the settings and copy the scenario link to share your run. The CSV and SVG exports include source attribution.

- [PID simulator](https://thomasthelliez.com/blog/resources/pid-simulator/) — compare a proportional controller with PD and PID on a synthetic axis. Check how often the command reaches its limit.
- [Robot balance simulator](https://thomasthelliez.com/blog/resources/robot-balance-simulator/) — see where the ideal capture point moves while the zero moment point stays fixed.
- [Sensor fusion visualizer](https://thomasthelliez.com/blog/resources/sensor-fusion-visualizer/) — compare heading errors when delayed wheel readings are treated as current or aligned with gyro measurements.

## Choose a question

| Example | What you can reproduce | Article |
| --- | --- | --- |
| [Camera geometry](ros2-camera-calibration/README.txt) | Six known projections, optical-to-base transforms and a deliberate principal-point error. | [ROS 2 calibration, TF2 and optical frames](https://thomasthelliez.com/blog/deep-dive-into-ros-2-camera-calibration-tf2-and-optical-frames/) |
| [Hand-eye validation](hand-eye-validation/README.txt) | Detect an inverted transform and see why pure translations can hide a mounting error. | [Hand-eye calibration and transform direction](https://thomasthelliez.com/blog/hand-eye-calibration-transform-direction-validation/) |
| [IMU lever arm](imu-lever-arm/README.txt) | Recover specific force at a body origin from a displaced, rotating sensor. | [IMU lever-arm compensation](https://thomasthelliez.com/blog/imu-lever-arm-acceleration-compensation/) |
| [ROS 2 architecture](ros2-architecture/README.txt) | Exercise a command guard and observer using local policy checks and static ROS package tests. | [ROS 2 architecture patterns](https://thomasthelliez.com/blog/ros-2-architecture-patterns-that-scale/) |
| [PID and MPC](pid-mpc/README.txt) | Replay a common plant, bounded commands, changing references and a disturbance. | [PID vs MPC](https://thomasthelliez.com/blog/pid-vs-mpc-in-robotics-a-practical-guide-for-ai-engineers/) |
| [Balance](robot-balance/README.txt) | Compare immediate and delayed capture points at constant height. | [How legged robots stay balanced](https://thomasthelliez.com/blog/how-quadruped-and-humanoid-robots-stay-balanced/) |
| [Sensor fusion](sensor-fusion/README.txt) | Compare gyro integration, stale wheel data and time-aligned yaw corrections. | [Sensor fusion in robotics](https://thomasthelliez.com/blog/what-is-sensor-fusion-in-robotics/) |
| [Jetson UART diagnostics](jetson-uart-diagnostics/README.txt) | Replay four synthetic device and permission cases without opening a port. | [UART on Jetson Orin Nano](https://thomasthelliez.com/blog/uart-protocol-on-jetson-orin-nano/) |
| [UART packet recovery](uart-packet-recovery/README.txt) | Exercise receiver bounds and recovery after missing bytes, insertions and bit flips. | [A bounded UART parser](https://thomasthelliez.com/blog/uart-packet-recovery-bounded-parser/) |
| [Isaac ROS compatibility](isaac-ros-compatibility/README.txt) | Compare host and container fixtures against a documented, archived release-3.2 profile. | [Isaac ROS on Orin Nano Super](https://thomasthelliez.com/blog/isaac-ros-on-nvidia-jetson-orin-nano-super/) |

## Run the examples locally

From the repository root, start with the balance example or run all eight standard-library suites.

```bash
python3 robot-balance/capture_point_example.py
python3 verify_examples.py --stdlib-only
```

The hand-eye and IMU examples use NumPy. To run all ten suites in a dedicated environment with Python 3.13 on Linux or macOS, use the commands below.

```bash
python3.13 -m venv .venv
.venv/bin/python -m pip install numpy==2.3.1
.venv/bin/python verify_examples.py
```

Run with assertions enabled. Once the dependencies are installed, the verification script works offline. The receiver writes its report in a temporary directory. The ROS 2 Jazzy runtime procedure in the architecture example requires its own setup.

[VALIDATION.json](VALIDATION.json) records the local checks for v1.1.0. Their scope is synthetic data, numerical logic and static package inspection. They do not establish ROS integration, hardware performance, real-time guarantees or device compatibility.

## Reuse and citation

Original code, fixtures, charts and documentation in this repository are available under the [MIT license](LICENSE). Keep the copyright and permission notice when redistributing the code. Linked third-party material remains subject to its own terms.

To cite an experiment, include the example name, release tag or commit, parameters and article URL. [CITATION.cff](CITATION.cff) provides machine-readable citation metadata for the repository.

**v1.1.0 · 12 December 2026** adds hand-eye validation, IMU lever-arm compensation, Jetson UART diagnostics, packet recovery and Isaac ROS fixtures to the [five original examples in v1.0.0](https://github.com/thomasthelliez/robotics-engineering-examples/tree/v1.0.0).
