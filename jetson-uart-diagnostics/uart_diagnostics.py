#!/usr/bin/env python3
"""Read-only Linux UART preflight. Never opens a serial device or changes settings.

Python 3.9+, standard library only. --demo uses invented observations; --inspect
reads metadata for one selected device and three fixed system information files.
It cannot establish pin mapping, electrical compatibility, exclusivity or RX/TX.
"""
import argparse
import json
import os
from pathlib import Path
import re
import stat
import sys

DEVICE = re.compile(r"tty(?:THS|S|ACM|USB)[0-9]+\Z")


def assess(observation):
    """Interpret observations, deliberately retaining unknowns as unknowns."""
    name = observation["device_name"]
    findings = []
    if observation.get("exists") is not True:
        findings.append("device_missing_or_unreadable")
    elif observation.get("character_device") is not True:
        findings.append("not_a_character_device")
    if observation.get("exists") is True:
        if observation.get("read_write_access") is False:
            findings.append("current_user_lacks_read_write_access")
        elif observation.get("read_write_access") is None:
            findings.append("permissions_unknown")

    sysfs_parts = Path(observation.get("sysfs_device") or "").parts
    usb_parent = any(re.fullmatch(r"usb[0-9]+", part) for part in sysfs_parts)
    transport = "USB" if usb_parent else "unconfirmed"
    if name.startswith(("ttyACM", "ttyUSB")) and not usb_parent:
        findings.append("usb_style_name_without_sysfs_confirmation")
    if name.startswith(("ttyTHS", "ttyS")):
        findings.append("tty_name_does_not_identify_header_pins")

    cmdline = observation.get("kernel_cmdline")
    if cmdline is None:
        findings.append("kernel_console_configuration_unknown")
    else:
        consoles = [x.split("=", 1)[1].split(",", 1)[0].removeprefix("/dev/")
                    for x in cmdline.split() if x.startswith("console=")]
        if name in consoles:
            findings.append("selected_device_is_named_as_kernel_console")
        else:
            findings.append("no_exact_console_match_is_not_exclusivity_proof")
    return {"device_name": name, "transport": transport, "findings": findings,
            "hardware_validation": "not_performed",
            "pin_mapping": "not_verified", "port_opened": False}


def read_info(path):
    """Read a bounded amount from fixed, non-device system information paths."""
    try:
        with Path(path).open("rb") as handle:
            return handle.read(8192).decode("utf-8", errors="replace").strip("\0\n ")
    except OSError:
        return None


def inspect(device):
    if not sys.platform.startswith("linux"):
        raise ValueError("--inspect requires Linux; --demo works without hardware")
    selected = Path(device)
    if not selected.is_absolute():
        raise ValueError("select an absolute /dev path")
    resolved = selected.resolve()
    if resolved.parent != Path("/dev") or not DEVICE.fullmatch(resolved.name):
        raise ValueError("select /dev/ttyTHS*, ttyS*, ttyACM*, ttyUSB*, or a symlink to one")
    observation = {"device_name": resolved.name, "selected_path": str(selected),
                   "resolved_path": str(resolved), "exists": False,
                   "character_device": None, "read_write_access": None,
                   "sysfs_device": None}
    try:
        info = resolved.stat()  # metadata only; no open() on /dev
        observation.update(exists=True, character_device=stat.S_ISCHR(info.st_mode),
                           owner_uid=info.st_uid, owner_gid=info.st_gid,
                           mode=stat.filemode(info.st_mode),
                           read_write_access=os.access(resolved, os.R_OK | os.W_OK))
    except OSError as error:
        observation["metadata_error"] = error.__class__.__name__
    sysfs = Path("/sys/class/tty") / resolved.name / "device"
    if sysfs.exists():
        observation["sysfs_device"] = str(sysfs.resolve())
    observation["kernel_cmdline"] = read_info("/proc/cmdline")
    observation["board_model"] = read_info("/proc/device-tree/model")
    observation["jetson_release"] = read_info("/etc/nv_tegra_release")
    return observation


DEMO_CASES = [
    {"case": "usb_access_denied", "device_name": "ttyACM0", "exists": True,
     "character_device": True, "read_write_access": False,
     "sysfs_device": "/sys/devices/platform/usb1/1-2/1-2:1.0/tty/ttyACM0",
     "kernel_cmdline": "quiet console=tty0"},
    {"case": "header_candidate_console_conflict", "device_name": "ttyTHS1",
     "exists": True, "character_device": True, "read_write_access": True,
     "sysfs_device": "/sys/devices/platform/bus@0/3100000.serial",
     "kernel_cmdline": "console=tty0 console=ttyTHS1,115200n8"},
    {"case": "metadata_incomplete", "device_name": "ttyUSB0", "exists": True,
     "character_device": True, "read_write_access": True, "sysfs_device": None,
     "kernel_cmdline": None},
    {"case": "missing_device", "device_name": "ttyTHS2", "exists": False,
     "character_device": None, "read_write_access": None, "sysfs_device": None,
     "kernel_cmdline": "console=ttyTCU0,115200"},
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--demo", action="store_true", help="use synthetic observations only")
    mode.add_argument("--inspect", metavar="/dev/DEVICE", help="Linux metadata only; never opens port")
    args = parser.parse_args()
    if args.demo:
        result = {"mode": "synthetic", "results": [
            {"case": case["case"], **assess(case)} for case in DEMO_CASES]}
    else:
        try:
            observed = inspect(args.inspect)
        except (ValueError, OSError, RuntimeError) as error:
            parser.error(str(error))
        result = {"mode": "read_only_metadata", "observations": observed,
                  "assessment": assess(observed)}
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
