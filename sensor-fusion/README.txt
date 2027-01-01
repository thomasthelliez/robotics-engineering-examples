IMU + encoder yaw fusion | Measuring the effect of encoder delay
Thomas Thelliez | Version 1.2.0 | 1 January 2027

Requires Python 3.9 or later and its standard library. Run these commands
from the directory containing the scripts. No robot, ROS or network needed.

COMPARE 31 DELAYS

Save delay_sweep.py and fusion_demo.py together. Run one command.

  python3 delay_sweep.py --output-dir build/sensor-fusion

Open build/sensor-fusion/delay-comparison.svg in a browser. The adjacent
delay-comparison.csv gives all 31 runs. Each scenario_url opens the same
parameters in the online visualizer. Running the command again replaces
only these two files in the chosen output directory.

Each run covers the same synthetic drive over 12 seconds. The sweep changes
only encoder arrival times, from 0 to 300 ms of delay in 10 ms increments.
A packet arriving after 12 s cannot affect a result. The three RMSE columns
measure yaw error across all 1,201 samples. The model uses a 100 Hz gyro,
20 Hz encoders, +0.8 deg/s bias and 0.15 gain per encoder update.

  Delay (ms)   Aligned (deg)   Stale (deg)   Gyro only (deg)
           0           0.315         0.315             5.559
         200           0.444         7.071             5.559

At 150 ms, treating a delayed packet as current still beats the gyro alone
on this trajectory. At 160 ms it gives a larger error. This crossover
depends on the motion, gain and synthetic errors. It cannot establish a
latency limit for a physical robot. The sweep uses unrounded generated
samples. The single-run replay below uses the rounded CSV inputs, so its
last decimal places may differ.

For the regression tests, run python3 test_delay_sweep.py from the
sensor-fusion directory in the full repository. The tests compare the
freshly generated CSV and SVG to the included files and verify the curve
geometry and numerical results.

REPLAY THE 200 MS RUN

With fusion_demo.py alone, run the following commands.
  python3 fusion_demo.py --self-test
  python3 fusion_demo.py --output-dir demo-output

The second command regenerates deterministic CSV inputs, results.csv,
metrics.json and yaw-error.svg. There is no random seed because the sensor
errors are explicit sine functions. To replay the generated input CSV files:
  python3 fusion_demo.py --input-dir demo-output --output-dir replay-output

You can instead download imu.csv, encoders.csv and truth.csv into one folder
and pass that folder with --input-dir. Input CSV files are never overwritten
in replay mode. Output files in --output-dir are replaced on repeat runs.

INPUTS AND UNITS
  imu.csv: time_s, gyro_z_rad_s. 1,201 samples at 100 Hz, 0 to 12 seconds.
    The rate at time t represents the preceding 10 ms interval; the initial
    row initializes time and its rate is not integrated.
  encoders.csv: capture_s, arrival_s, left_m, right_m. 241 packets at 20 Hz.
    Distances are cumulative since t=0, after conversion from encoder ticks
    using assumed correct wheel radii. Arrival is capture + 0.2 seconds.
    The final four packets arrive after the 12-second evaluation horizon.
  truth.csv: time_s, yaw_rad. Simulator truth used ONLY to evaluate errors,
    never by estimate(). All headings use the known initial yaw of zero.

MODEL
  Differential drive on a plane, track width b=0.4 m, forward speed 0.5 m/s.
  Positive yaw is counterclockwise about the upward z-axis. Code uses radians;
  published errors use degrees. Yaw is unwrapped, not normalized to +/-pi.
  True turn rate is 0 deg/s (0-2 s), +60 (2-5 s), 0 (5-7 s), -45 (7-10 s),
  then 0 (10-12 s). Abrupt transitions are a teaching simplification.
  Gyro error: +0.8 deg/s bias + 0.1*sin(2*pi*0.9*t) deg/s.
  Encoder heading error: 0.6*sin(2*pi*1.3*t) + 0.25*sin(2*pi*0.7*t) degrees.
  This bounded encoder error is deliberately favorable: no wheel slip,
  wheel-radius/track calibration drift, missed ticks or correlated drift.
  The generator maps that heading error to opposite left/right distance
  errors. It is an invented input signal, not a sensor noise specification.

ESTIMATOR AND FAULT
  Predict yaw by integrating the gyro at 100 Hz. At each encoder arrival,
  obtain wheel_yaw=(right_m-left_m)/b. Correct 15% toward the wheel reference.
  Aligned: reference = wheel_yaw + gyro integral between capture and arrival.
  Fault: reference = wheel_yaw, treating the old heading as if measured now.
  Both runs receive the identical packets, delays and sensor errors.
  For a constant 60 deg/s turn, 0.2 s of uncompensated age is 12 degrees.

  This is a fixed-gain complementary update, not an EKF. Propagation and the
  time-aligned reference reuse gyro increments; no independent-measurement
  covariance or statistical optimality is claimed. The code only supports
  acquisition/arrival timestamps on the IMU time grid, finite inputs,
  ordered unique acquisition times, and known delay in a shared clock.
  It does not estimate unknown clock offsets or calibrate gyro bias.

EXPECTED OUTPUT (rounded to three decimals, from the published CSV inputs)
  run                  RMSE deg   max absolute deg   final error deg
  gyro_only              5.559          9.612             +9.612
  aligned_fusion         0.444          0.801             +0.683
  wrong_time_fusion      7.071         11.993             +0.544

  RMSE includes every one of the 1,201 samples, including initialization.
  These are synthetic yaw errors, not position errors or hardware benchmarks.
  Final error alone hides the large timing-fault errors during turns.
  Floating-point/libm differences may affect trailing digits across platforms.

LIMITS
  No camera, GNSS, accelerometer integration, 3D orientation, position estimate,
  map, ROS node, actuator command or hardware validation. No absolute heading
  is observed: both encoders and gyro can drift on a real robot. A long-run
  shared bias or wheel slip can defeat this example's favorable result.

PRIMARY REFERENCES (documentation checked 2026-12-03)
  Differential-drive kinematics (ros2_control Rolling documentation):
  https://control.ros.org/rolling/doc/ros2_controllers/doc/mobile_robot_kinematics.html
  Coordinate conventions (REP-103 source):
  https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst
  Avoid double-counting encoder-derived measurements (robot_localization):
  https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/configuring_robot_localization.rst
  Temporal calibration and timestamps (Kalibr camera-IMU calibration):
  https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration

These references support conventions and engineering cautions. The small
synthetic experiment and its results are original to this tutorial; it does
not implement or benchmark any of those software projects.

Source and reuse
Thomas Thelliez | Version 1.2.0 | 1 January 2027
https://thomasthelliez.com/blog/what-is-sensor-fusion-in-robotics/
Compare yaw errors for delayed and time-aligned measurements.
For the original code, fixtures and charts, retain the MIT notice at
https://github.com/thomasthelliez/robotics-engineering-examples/blob/v1.2.0/LICENSE
Third-party material remains subject to its own terms.
