Isaac ROS / Orin Nano inventory and archived-profile diagnostic
Reviewed: 2026-12-04
Article: https://thomasthelliez.com/blog/isaac-ros-on-nvidia-jetson-orin-nano-super/

Purpose
A small read-only inventory distinguishes Jetson host observations from container
observations. Its sole prerequisite profile is Isaac ROS release-3.2 on an
Orin Nano with Ubuntu 22.04 and the exact reviewed L4T mappings below.
It is an independent educational tool, not an NVIDIA utility or support verdict.

Requirements and commands
Python 3.9+ standard library, no packages to install. Save all five files together.
Run outside the development container on the Jetson host:
  python3 isaac_inventory.py --scope host --target release-3.2
Run the synthetic examples on any computer with Python:
  python3 isaac_inventory.py --fixture host-example.json
  python3 isaac_inventory.py --fixture container-mismatch.json
  PYTHONDONTWRITEBYTECODE=1 python3 -m unittest -v test_isaac_inventory.py
The second example intentionally exits 1. Both fixtures are invented inputs,
not inventory captured on a Jetson. Fixture scope comes from JSON, not --scope.

Expected results
host-example.json: host_prerequisites_match, runtime_readiness not_tested.
container-mismatch.json: incomplete, runtime_readiness not_tested, Jazzy shell.
--target release-5.1: outside_profile; NOT a statement of unsupported hardware.
Tests: 19 synthetic checks, no Jetson/ROS/Docker/GPU installation used.
Exit 0 = narrow host prerequisites match; 1 = review required; 2 = invalid input.
No automatic repair, installation, network access, subprocess or file writes.
Only stdout/stderr are emitted; redirect stdout yourself to keep a report.

Allowlisted observations
platform.machine(), /etc/os-release (ID/VERSION_ID only), /etc/nv_tegra_release,
/proc/device-tree/model, existence of /.dockerenv and /run/.containerenv,
and the current shell's ROS_DISTRO. No credentials, environment dump or package
inventory is collected. Missing/unreadable facts remain unknown.

Interpretation and limits
L4T 36.4.0 maps to JetPack 6.1; L4T 36.4.3 maps to JetPack 6.2.
Other 36.x patches return incomplete pending manual review. Other L4T generations
mismatch this old profile. L4T alone does not establish a complete JetPack install.
A model name does not prove memory capacity, power mode, carrier compatibility or
firmware. A caller-declared host scope and two container markers cannot reliably
detect every namespace/virtualization environment. Run on the actual host.
ROS_DISTRO reports the sourced shell, not installed distributions or container
runtime readiness. An unset value on the host is normal before entering Docker.
A different sourced host distribution does not establish what is in the container.
No CUDA/TensorRT libraries, device access, container startup, sensors, ROS graph,
free memory/storage, thermal behavior, timing, security or application are tested.
All runtime_readiness results remain not_tested, including prerequisite matches.

Version review
The checker is deliberately narrower than NVIDIA's supported platform tables.
Current releases can support Orin with newer JetPack/ROS combinations; use their
own complete instructions. NVIDIA's 4.6 table includes Orin + JetPack 7.2 + Jazzy;
5.1 uses Lyrical, with 7.2 in its table and 7.2.1 added in its release notes.
Do not use a 3.2 launch script as a newer release's installation recipe.

Primary references checked 2026-12-04
https://nvidia-isaac-ros.github.io/v/release-3.2/getting_started/index.html
https://developer.nvidia.com/embedded/jetpack-archive
https://nvidia-isaac-ros.github.io/v/release-4.6/getting_started/index.html
https://nvidia-isaac-ros.github.io/v/release-5.1/getting_started/index.html
https://nvidia-isaac-ros.github.io/v/release-5.1/releases/index.html
https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/quick_start.html

Validation scope
The accompanying unit tests exercise parser behavior and conservative decisions
for unknown/mismatched facts. They do not prove this collector on every Linux
image. Review the small source before use, and independently validate the actual
package quickstart and sensors on your equipment.

Source and reuse
Thomas Thelliez | Example edition 2026-12-12
https://thomasthelliez.com/blog/isaac-ros-on-nvidia-jetson-orin-nano-super/
Compare host and container inventories against explicit compatibility rules.
For original example code and fixtures, retain the MIT notice at
https://github.com/thomasthelliez/robotics-engineering-examples/blob/v1.1.0/LICENSE
Third-party material remains subject to its own terms.
