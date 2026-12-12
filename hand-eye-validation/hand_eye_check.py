"""Synthetic eye-in-hand convention checker; Python 3 + NumPy, no ROS/OpenCV.

T_A_B maps homogeneous column coordinates in B into A. All lengths are metres.
This checks closure of paired observations; it does not estimate calibration.
"""
import argparse
import copy
import itertools
import json
from pathlib import Path
import numpy as np


def transform(value):
    t = np.asarray(value, dtype=float)
    if t.shape != (4, 4) or not np.isfinite(t).all():
        raise ValueError("Expected a finite 4x4 transform")
    r = t[:3, :3]
    if (not np.allclose(t[3], [0, 0, 0, 1], atol=1e-8, rtol=0)
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-8, rtol=0)
            or not np.isclose(np.linalg.det(r), 1, atol=1e-8, rtol=0)):
        raise ValueError("Expected a proper rigid transform")
    return t


def angle_degrees(r):
    skew = np.array([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]])
    return float(np.degrees(np.arctan2(np.linalg.norm(skew)/2,
                                      (np.trace(r)-1)/2)))


def check(data):
    if data.get("units") != "metres":
        raise ValueError("Declare units as metres; convert values before checking")
    x = transform(data["gripper_from_camera"])
    samples = data["samples"]
    if len(samples) < 2:
        raise ValueError("At least two pose pairs are required")
    ids = [row["id"] for row in samples]
    if not all(isinstance(i, str) and i for i in ids) or len(set(ids)) != len(ids):
        raise ValueError("Sample IDs must be unique non-empty strings")
    targets = [transform(s["base_from_gripper"]) @ x @
               transform(s["camera_from_target"]) for s in samples]
    pairs = list(itertools.combinations(targets, 2))
    return {
        "pose_pairs": len(targets),
        "comparisons": len(pairs),
        "max_target_translation_m": max(float(np.linalg.norm(a[:3, 3]-b[:3, 3]))
                                        for a, b in pairs),
        "max_target_rotation_deg": max(angle_degrees(a[:3, :3].T @ b[:3, :3])
                                       for a, b in pairs),
        "meaning": "Pairwise stationary-target scatter; not absolute accuracy or observability",
    }


def pose(axis, degrees, xyz):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    a = np.radians(degrees)
    t = np.eye(4)
    t[:3, :3] += np.sin(a)*k + (1-np.cos(a))*(k@k)
    t[:3, 3] = xyz
    return t


def fixture(degenerate=False):
    x = pose([1, 2, -1], 23, [.06, -.03, .10])
    y = pose([0, 1, 0], 15, [.8, .2, .5])
    settings = [([1, 0, 0], 0), ([1, 0, 0], 25), ([0, 1, 0], -35),
                ([0, 0, 1], 45), ([1, 1, 0], 30), ([1, 0, 1], -20)]
    samples = []
    for i, (axis, degrees) in enumerate(settings):
        b = pose(axis, 0 if degenerate else degrees, [.2+.04*i, .03*i, .3-.02*i])
        c = np.linalg.inv(x) @ np.linalg.inv(b) @ y
        samples.append({"id": f"pose-{i}", "base_from_gripper": b.tolist(),
                        "camera_from_target": c.tolist()})
    return {"units": "metres", "gripper_from_camera": x.tolist(), "samples": samples}


def self_test():
    good = fixture()
    rows = {"correct": check(good)}
    assert rows["correct"]["max_target_translation_m"] < 1e-12
    assert rows["correct"]["max_target_rotation_deg"] < 1e-10
    inverse = copy.deepcopy(good)
    inverse["gripper_from_camera"] = np.linalg.inv(transform(good["gripper_from_camera"])).tolist()
    rows["inverse_mount"] = check(inverse)
    assert rows["inverse_mount"]["max_target_translation_m"] > .01
    units = copy.deepcopy(good)
    for s in units["samples"]:
        t = transform(s["camera_from_target"]).copy()
        t[:3, 3] *= 1000
        s["camera_from_target"] = t.tolist()
    rows["target_translation_times_1000"] = check(units)
    assert rows["target_translation_times_1000"]["max_target_translation_m"] > 1
    shifted = copy.deepcopy(good)
    cs = [s["camera_from_target"] for s in shifted["samples"]]
    for i, s in enumerate(shifted["samples"]):
        s["camera_from_target"] = cs[(i+1) % len(cs)]
    rows["shifted_pairing"] = check(shifted)
    assert rows["shifted_pairing"]["max_target_translation_m"] > .01
    degenerate = fixture(True)
    wrong = transform(degenerate["gripper_from_camera"]).copy()
    wrong[0, 3] += .1
    degenerate["gripper_from_camera"] = wrong.tolist()
    rows["pure_translation_wrong_mount_by_100mm"] = check(degenerate)
    assert rows["pure_translation_wrong_mount_by_100mm"]["max_target_translation_m"] < 1e-12
    # Independent algebra check for every pair: A X = X D.
    x = transform(good["gripper_from_camera"])
    for si, sj in itertools.combinations(good["samples"], 2):
        a = np.linalg.inv(transform(sj["base_from_gripper"])) @ transform(si["base_from_gripper"])
        d = transform(sj["camera_from_target"]) @ np.linalg.inv(transform(si["camera_from_target"]))
        assert np.allclose(a @ x, x @ d, atol=1e-12, rtol=0)
    # Reject improper matrices and ambiguous record identities.
    bad_values = [np.eye(3), np.diag([-1, 1, 1, 1]), np.full((4, 4), np.nan), np.eye(4)*2]
    rejected = 0
    for value in bad_values:
        try:
            transform(value)
        except ValueError:
            rejected += 1
    for mutate in [lambda d: d.update(units="millimetres"),
                   lambda d: d.update(samples=d["samples"][:1]),
                   lambda d: d["samples"][1].update(id=d["samples"][0]["id"])]:
        bad = copy.deepcopy(good)
        mutate(bad)
        try:
            check(bad)
        except ValueError:
            rejected += 1
    assert rejected == 7
    return {"scenarios": rows, "rejected_invalid_inputs": rejected,
            "relative_motion_pairs_checked": 15, "numpy": np.__version__}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", type=Path)
    parser.add_argument("--test", action="store_true")
    parser.add_argument("--write-example", type=Path)
    args = parser.parse_args()
    if args.write_example:
        args.write_example.write_text(json.dumps(fixture(), indent=2)+"\n")
    if args.test:
        print(json.dumps(self_test(), indent=2))
    elif args.input:
        print(json.dumps(check(json.loads(args.input.read_text())), indent=2))
    elif not args.write_example:
        parser.error("Provide an input JSON, --test, or --write-example")
