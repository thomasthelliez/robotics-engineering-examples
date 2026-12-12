"""Refer specific force from a rigidly mounted IMU to a body-fixed origin.

NumPy only. Input/output names encode SI units and frame directions. This is
rigid-body geometry, not an estimator, gravity remover or ROS node.
"""
import argparse
import copy
import json
from pathlib import Path
import numpy as np

G = 9.80665


def vector(value):
    a = np.asarray(value, dtype=float)
    if a.shape != (3,) or not np.isfinite(a).all():
        raise ValueError("Expected a finite three-vector")
    return a


def rotation(value):
    r = np.asarray(value, dtype=float)
    if (r.shape != (3, 3) or not np.isfinite(r).all()
            or not np.allclose(r.T@r, np.eye(3), atol=1e-8, rtol=0)
            or not np.isclose(np.linalg.det(r), 1, atol=1e-8, rtol=0)):
        raise ValueError("Expected a proper 3x3 rotation")
    return r


def convert(data):
    R_BS = rotation(data["rotation_body_from_sensor"])
    r = vector(data["origin_to_sensor_body_m"])
    f = R_BS @ vector(data["specific_force_sensor_m_s2"])
    omega = R_BS @ vector(data["angular_velocity_sensor_rad_s"])
    alpha = R_BS @ vector(data["angular_acceleration_sensor_rad_s2"])
    rotational = np.cross(alpha, r) + np.cross(omega, np.cross(omega, r))
    return {"specific_force_origin_body_m_s2": (f-rotational).tolist(),
            "rotational_acceleration_body_m_s2": rotational.tolist(),
            "meaning": "Specific force at origin, expressed in body axes; gravity is not removed"}


def rz(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def rx(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[1., 0, 0], [0, c, -s], [0, s, c]])


def package(R_BS, r, f_body, omega_body, alpha_body):
    return {"rotation_body_from_sensor": R_BS.tolist(),
            "origin_to_sensor_body_m": list(r),
            "specific_force_sensor_m_s2": (R_BS.T@f_body).tolist(),
            "angular_velocity_sensor_rad_s": (R_BS.T@omega_body).tolist(),
            "angular_acceleration_sensor_rad_s2": (R_BS.T@alpha_body).tolist()}


def fixture():
    # Instantaneous yaw rate2rad/s, acceleration3rad/s2, origin stationary.
    return package(rz(np.pi/2), [.25, 0, 0], np.array([-1., .75, G]),
                   np.array([0., 0, 2]), np.array([0., 0, 3]))


def self_test():
    cases = {
        "stationary": package(np.eye(3), [.25, 0, 0], np.array([0., 0, G]), np.zeros(3), np.zeros(3)),
        "constant_yaw": package(np.eye(3), [.25, 0, 0], np.array([-1., 0, G]), np.array([0., 0, 2]), np.zeros(3)),
        "yaw_acceleration": package(np.eye(3), [.25, 0, 0], np.array([-1., .75, G]), np.array([0., 0, 2]), np.array([0., 0, 3])),
        "rotated_sensor": fixture(),
        "zero_offset": package(rx(.3), [0., 0, 0], np.array([.2, -.1, G]), np.array([.4, .5, 2]), np.array([.2, -.3, 3])),
    }
    results = {}
    for name, data in cases.items():
        result = convert(data)
        expected = [.2, -.1, G] if name == "zero_offset" else [0., 0, G]
        assert np.allclose(result["specific_force_origin_body_m_s2"], expected, atol=1e-12, rtol=0)
        results[name] = result
    faults = {}
    for name in ["wrong_offset_sign", "sensor_rotation_omitted", "angular_acceleration_omitted"]:
        data = fixture()
        if name == "wrong_offset_sign":
            data["origin_to_sensor_body_m"] = [-.25, 0, 0]
        elif name == "sensor_rotation_omitted":
            data["rotation_body_from_sensor"] = np.eye(3).tolist()
        else:
            data["angular_acceleration_sensor_rad_s2"] = [0., 0, 0]
        value = np.asarray(convert(data)["specific_force_origin_body_m_s2"])
        faults[name] = float(np.linalg.norm(value-[0, 0, G]))
    assert np.isclose(faults["wrong_offset_sign"], 2.5)
    assert faults["sensor_rotation_omitted"] > 1
    assert np.isclose(faults["angular_acceleration_omitted"], .75)
    # Independent reference: differentiate a world-position trajectory, not
    # the cross-product formula, to obtain the sensor's acceleration.
    r = np.array([.25, -.08, .12])
    R_BS = rx(.4) @ rz(-.7)
    gravity = np.array([0., 0, -G])
    def orientation(t):
        return rz(.3+1.2*t+.5*.7*t*t)
    def position(t):
        return np.array([.1*t*t, -.05*t*t, .2*t])+orientation(t)@r
    errors = []
    for t in [0., .2, .4, .7]:
        h = 1e-4
        acceleration = (position(t+h)-2*position(t)+position(t-h))/(h*h)
        f_body = orientation(t).T @ (acceleration-gravity)
        data = package(R_BS, r, f_body, np.array([0., 0, 1.2+.7*t]), np.array([0., 0, .7]))
        expected = orientation(t).T @ (np.array([.2, -.1, 0.])-gravity)
        error = float(np.linalg.norm(np.asarray(convert(data)["specific_force_origin_body_m_s2"])-expected))
        assert error < 1e-6
        errors.append({"t_s": t, "error_m_s2": error})
    rejected = 0
    for key, value in [("rotation_body_from_sensor", np.eye(4).tolist()),
                       ("rotation_body_from_sensor", np.diag([-1, 1, 1]).tolist()),
                       ("rotation_body_from_sensor", (2*np.eye(3)).tolist()),
                       ("origin_to_sensor_body_m", [0, 0]),
                       ("specific_force_sensor_m_s2", [0, float("nan"), 0])]:
        data = fixture()
        data[key] = value
        try:
            convert(data)
        except ValueError:
            rejected += 1
    assert rejected == 5
    rng = np.random.default_rng(20261211)
    noise = rng.normal(0, .01, 10001)
    noise_results = []
    for dt in [.01, .1]:
        derivative = (noise[2:]-noise[:-2])/(2*dt)
        rms = float(np.sqrt(np.mean((.25*derivative)**2)))
        predicted = .25*.01/(np.sqrt(2)*dt)
        assert abs(rms/predicted-1) < .03
        noise_results.append({"dt_s":dt, "tangential_noise_rms_m_s2":rms,
                              "analytical_rms_m_s2":float(predicted), "samples":len(derivative)})
    return {"known_cases":results, "fault_residual_m_s2":faults,
            "independent_trajectory":errors, "invalid_inputs_rejected":rejected,
            "derivative_noise":noise_results, "numpy":np.__version__,
            "scope":"Synthetic geometry and independent white-noise samples; no ROS or hardware test"}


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
        print(json.dumps(convert(json.loads(args.input.read_text())), indent=2))
    elif not args.write_example:
        parser.error("Provide JSON input, --test, or --write-example")
