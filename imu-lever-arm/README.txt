IMU lever-arm specific-force conversion — 11 December 2026

Requirements: Python 3 and NumPy. Tested CPython3.13.5, NumPy2.3.1.
Run:
  python3 imu_lever_arm.py --test
  python3 imu_lever_arm.py example.json

Input fields:
  rotation_body_from_sensor: proper3x3 rotation mapping sensor column vectors to body
  origin_to_sensor_body_m: fixed origin-to-sensor vector in body axes, metres
  specific_force_sensor_m_s2: accelerometer specific force in sensor axes, m/s2
  angular_velocity_sensor_rad_s: angular velocity in sensor axes, rad/s
  angular_acceleration_sensor_rad_s2: angular acceleration in sensor axes, rad/s2

The sensor and reference origin must be fixed on the same rigid body.
The local gravity vector is assumed equal at both points.
Output is SPECIFIC FORCE at the origin in BODY axes. Gravity is NOT removed.
To obtain world linear acceleration separately, rotate specific force into the
world with a valid orientation estimate and add the world gravity vector.
Inputs that already have gravity removed require a distinct consistent contract.

The code subtracts alpha cross r and omega cross (omega cross r), after rotating
the measured vectors into body axes. It does not estimate alpha, orientation,
gravity, bias, timestamps or covariance, and it cannot verify actual frame labels.
Check deployed drivers/estimators to avoid applying existing compensation twice.

Tests: five known cases; three injected sign/frame/omitted-term mistakes compared
against known truth; four independently differentiated world-trajectory positions;
five invalid matrix/vector inputs; two seeded gyro derivative noise experiments.
The noise experiment uses10001 independent draws at sigma0.01rad/s, seed20261211,
and9999 central differences for each assumed sample interval. It is not a sensor
bandwidth model or a recommendation to lower sample rate. Central differentiation
uses a future sample and needs buffering/alignment in an online implementation.

All results are synthetic. No hardware, ROS node, localization filter or provider
API was tested. Real mount flex, moving joints, sensor bias, time error and noise
require their own model and validation; this is a geometry fixture, not a filter.

Source and reuse
Thomas Thelliez | Example edition 2026-12-12
https://thomasthelliez.com/blog/imu-lever-arm-acceleration-compensation/
Rotate specific force and compensate for the rigid sensor offset.
For original example code and fixtures, retain the MIT notice at
https://github.com/thomasthelliez/robotics-engineering-examples/blob/v1.1.0/LICENSE
Third-party material remains subject to its own terms.
