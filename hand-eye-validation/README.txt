Hand-eye transform convention checker — 11 December 2026

Files: hand_eye_check.py, example.json.
Requirements: Python 3 and NumPy. Tested with CPython 3.13.5, NumPy 2.3.1.
No ROS, OpenCV, hardware, network or calibration solver is used.

Run:
  python3 hand_eye_check.py --test
  python3 hand_eye_check.py example.json

Input contract:
  units: "metres"
  gripper_from_camera: a 4x4 rigid transform mapping camera into gripper
  samples: at least two records, each with a unique non-empty string id,
           base_from_gripper and camera_from_target (both 4x4).
Matrices act on homogeneous COLUMN coordinates. All translations are metres.
Each pair must describe the same physical observation. The camera frame must
be exactly the frame used by the target pose estimator, including optical axes.
The checker cannot verify acquisition timestamps, frame labels or actual units.

Output is maximum pairwise stationary-target translation and rotation scatter.
No universal pass threshold is supplied. The target must be fixed in the base;
the camera must be rigidly attached to the gripper. This is the eye-in-hand case.
Use independent validation poses after fitting with a separate calibration tool.

--test runs five synthetic scenarios, rejects seven malformed inputs, and checks
15 relative-motion identities. The fixtures are algebraic rigid-body geometry,
not an image visibility, sensor-noise, physical-robot or solver benchmark.
The pure-translation counterexample has a mount translation wrong by 100 mm
and essentially zero target scatter. Closure is necessary but not sufficient.

Changing frames, mount, optics, board scale or kinematics requires review of the
calibration assumptions. Validate motion coverage and a physical reference.
For your own file: python3 hand_eye_check.py your_validation_observations.json

Source and reuse
Thomas Thelliez | Example edition 2026-12-12
https://thomasthelliez.com/blog/hand-eye-calibration-transform-direction-validation/
Compose hand-eye transforms and check an independent known reference.
For original example code and fixtures, retain the MIT notice at
https://github.com/thomasthelliez/robotics-engineering-examples/blob/v1.1.0/LICENSE
Third-party material remains subject to its own terms.
