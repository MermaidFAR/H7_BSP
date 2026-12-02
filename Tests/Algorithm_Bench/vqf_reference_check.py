"""Independent float64, causal 6D VQF oracle. No binding to firmware or to a VQF package.

Laidig & Seel, Information Fusion 91 (2023), Appendices A, C–E:
https://doi.org/10.1016/j.inffus.2022.10.014 and https://arxiv.org/pdf/2203.17024
Default tuning and multi-rate update convention: https://vqf.readthedocs.io/en/stable/
"""

import argparse
import io
import json
import math
from pathlib import Path
import subprocess

import numpy as np


GYRO_DT = 1 / 2000
ACC_DT = 1 / 250
DECIMATION = 8
GRAVITY = 9.80665
SEED = 21473
BIAS = np.array([0.020, -0.015, 0.010])
Z_AXIS = np.array([0.0, 0.0, 1.0])
IDENTITY = np.eye(3)
CLIP = math.radians(2)
REST_SAMPLES = round(1.5 / ACC_DT)
DURATIONS = dict(static_bias=10, tilt_sine=3, yaw_spin_rest=5,
                 linear_accel_burst=18, initial_tilt_align=3)
COLUMN_NAMES = "qw,qx,qy,qz,bx,by,bz,rest"


def unit(array):
    return array / np.linalg.norm(array, axis=-1, keepdims=True)


def compose(q, p):
    w, x, y, z = q
    a, b, c, d = p
    return np.array([w*a-x*b-y*c-z*d, w*b+x*a+y*d-z*c,
                     w*c-x*d+y*a+z*b, w*d+x*c-y*b+z*a])


def rotation(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


class Butterworth:
    """Bilinear transform of the analog second-order Butterworth; direct form I."""

    def __init__(self, tau, dt):
        k = math.tan(dt / (math.sqrt(2) * tau))
        den = 1 + math.sqrt(2)*k + k*k
        self.b = k*k / den
        self.a1 = 2*(k*k - 1) / den
        self.a2 = (1 - math.sqrt(2)*k + k*k) / den
        self.warmup = math.ceil(tau / dt)
        self.count = 0
        self.mean = None

    def __call__(self, x):
        if self.count < self.warmup:
            self.count += 1
            self.mean = x.copy() if self.count == 1 else self.mean + (x-self.mean)/self.count
            if self.count == self.warmup:
                # Equilibrium histories for a constant input equal to the startup mean.
                self.x1 = self.x2 = self.y1 = self.y2 = self.mean
            return self.mean
        y = self.b*(x + 2*self.x1 + self.x2) - self.a1*self.y1 - self.a2*self.y2
        self.x2, self.x1 = self.x1, x
        self.y2, self.y1 = self.y1, y
        return y


class Reference6D:
    def __init__(self):
        self.gyro_q = np.array([1.0, 0.0, 0.0, 0.0])
        self.tilt_q = self.gyro_q.copy()
        self.rest_gyro_lp = Butterworth(0.5, GYRO_DT)
        self.rest_acc_lp = Butterworth(0.5, ACC_DT)
        self.gravity_lp = Butterworth(3.0, ACC_DT)
        self.rotation_lp = Butterworth(3.0, ACC_DT)
        self.horizontal_bias_lp = Butterworth(3.0, ACC_DT)
        self.rest_count = 0
        self.bias = np.zeros(3)
        # All covariances in (rad/s)^2. Steady-state Riccati equations, Appendix E.
        self.initial_variance = math.radians(0.5)**2
        self.cov = self.initial_variance * IDENTITY
        self.process_variance = math.radians(0.1)**2 * ACC_DT / 100.0
        motion = self.measurement_variance(0.1)
        self.motion_noise = np.diag([motion, motion, motion/0.0001])
        self.rest_noise = self.measurement_variance(0.03) * IDENTITY

    def measurement_variance(self, sdev_deg_s):
        variance = math.radians(sdev_deg_s)**2
        return variance + variance**2 / self.process_variance

    @property
    def at_rest(self):
        return self.rest_count >= REST_SAMPLES

    def gyro(self, sample):
        self.rest_rate = self.rest_gyro_lp(sample)
        if (np.linalg.norm(sample - self.rest_rate) >= CLIP
                or np.any(np.abs(self.rest_rate) > CLIP)):
            self.rest_count = 0
        step = (sample - self.bias) * GYRO_DT
        angle = np.linalg.norm(step)
        if angle > 0:
            dq = np.r_[math.cos(angle/2), step*(math.sin(angle/2)/angle)]
            self.gyro_q = unit(compose(self.gyro_q, dq))

    def accel(self, sample):
        if np.linalg.norm(sample - self.rest_acc_lp(sample)) < 0.5:
            self.rest_count += 1
        else:
            self.rest_count = 0

        vertical = unit(rotation(self.tilt_q) @ self.gravity_lp(rotation(self.gyro_q) @ sample))
        # Shortest arc taking the estimated up vector to the earth Z axis.
        axis = np.cross(vertical, Z_AXIS)
        axis_norm = np.linalg.norm(axis)
        if axis_norm:
            half = math.atan2(axis_norm, vertical[2]) / 2
            align = np.r_[math.cos(half), math.sin(half)*axis/axis_norm]
            self.tilt_q = unit(compose(align, self.tilt_q))
        elif vertical[2] < 0:
            self.tilt_q = compose(np.array([0., 1., 0., 0.]), self.tilt_q)

        r = rotation(self.attitude())
        c = self.rotation_lp(r)
        horizontal_bias = self.horizontal_bias_lp(r[:2] @ self.bias)
        if self.at_rest:
            c, noise, observation = IDENTITY, self.rest_noise, self.rest_rate
        else:
            # Eq. (19): the horizontal bias is opposite the inclination correction.
            observation = np.r_[horizontal_bias - axis[:2]/ACC_DT, 0.]
            noise = self.motion_noise
        self.cov += np.diag((self.cov.diagonal() < self.initial_variance) * self.process_variance)
        gain = np.linalg.solve(c @ self.cov @ c.T + noise, c @ self.cov).T
        innovation = np.clip(observation - c @ self.bias, -CLIP, CLIP)
        self.bias = np.clip(self.bias + gain @ innovation, -CLIP, CLIP)
        # Joseph form keeps symmetry and PSD without inverting an innovation matrix.
        am = IDENTITY - gain @ c
        self.cov = am @ self.cov @ am.T + gain @ noise @ gain.T

    def attitude(self):
        return unit(compose(self.tilt_q, self.gyro_q))


def trajectories(name):
    """Ground truth is analytic Z-Y-X. Gyro is an interval-midpoint sample;
    accelerometer and attitude correspond to the end of that interval."""
    n = round(DURATIONS[name]/GYRO_DT)
    t = np.arange(1, n+1) * GYRO_DT
    mid = t - GYRO_DT/2
    gyro = np.zeros((n, 3))
    roll, pitch, yaw = np.zeros((3, n))
    if name == "tilt_sine":
        omega_r, omega_p = 2*np.pi*0.8, 2*np.pi*0.5
        roll = np.radians(25)*np.sin(omega_r*t)
        pitch = np.radians(18)*np.sin(omega_p*t)
        roll_mid = np.radians(25)*np.sin(omega_r*mid)
        roll_dot = np.radians(25)*omega_r*np.cos(omega_r*mid)
        pitch_dot = np.radians(18)*omega_p*np.cos(omega_p*mid)
        gyro = np.column_stack((roll_dot, pitch_dot*np.cos(roll_mid), -pitch_dot*np.sin(roll_mid)))
    elif name == "yaw_spin_rest":
        gyro[(mid >= 1) & (mid < 3), 2] = np.pi
        yaw = np.pi*np.clip(t-1, 0, 2)
    elif name == "initial_tilt_align":
        roll.fill(np.radians(25))
        pitch.fill(np.radians(-18))

    up_body = np.column_stack((-np.sin(pitch), np.cos(pitch)*np.sin(roll),
                               np.cos(pitch)*np.cos(roll)))
    acc = GRAVITY * up_body
    if name == "static_bias":
        rng = np.random.default_rng(SEED)
        gyro += BIAS + rng.normal(0, 0.0002, size=gyro.shape)
        acc += rng.normal(0, 0.005, size=acc.shape)
    elif name == "linear_accel_burst":
        acc[(t >= 1) & (t < 1.5), 0] += 2*GRAVITY
    # Quantize the sensor stream once. The independent algorithms see identical
    # binary32 wire inputs; all subsequent reference state/math stays binary64.
    wire = np.column_stack((acc, gyro)).astype(np.float32).astype(np.float64)
    return t, wire, up_body, yaw


def run_reference(wire):
    state = Reference6D()
    rows = np.empty((len(wire), 8))
    for i, row in enumerate(wire):
        state.gyro(row[3:])
        if (i+1) % DECIMATION == 0:
            state.accel(row[:3])
        rows[i, :4] = state.attitude()
        rows[i, 4:7] = state.bias
        rows[i, 7] = state.at_rest
    return rows


def run_firmware(exe, wire):
    csv = io.StringIO()
    np.savetxt(csv, wire, delimiter=",", fmt="%.17g")
    run = subprocess.run([str(exe)], input=csv.getvalue(), capture_output=True, text=True)
    if run.returncode:
        raise RuntimeError(f"VQF runner returned {run.returncode}: {run.stderr}")
    data = io.StringIO(run.stdout)
    if data.readline().strip() != COLUMN_NAMES:
        raise ValueError("unexpected VQF output columns")
    values = np.loadtxt(data, delimiter=",", ndmin=2)
    if values.shape != (len(wire), 8) or not np.isfinite(values).all():
        raise ValueError("incomplete or non-finite VQF output")
    if np.any(~np.isin(values[:, 7], [0, 1])) or np.any(np.linalg.norm(values[:, :4], axis=1) == 0):
        raise ValueError("invalid VQF quaternion or rest flag")
    mean_us = float(next(line.removeprefix("mean_step_us=") for line in run.stderr.splitlines()
                         if line.startswith("mean_step_us=")))
    if not math.isfinite(mean_us) or mean_us <= 0:
        raise ValueError("invalid VQF timing")
    return values, mean_us


def attitude_distance(q, p):
    q, p = unit(q), unit(p)
    p = np.where(np.sum(q*p, axis=1, keepdims=True) < 0, -p, p)
    return np.degrees(4*np.arctan2(np.linalg.norm(q-p, axis=1), np.linalg.norm(q+p, axis=1)))


def inclination_error(q, up_body):
    w, x, y, z = unit(q).T
    estimated = np.column_stack((2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)))
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(estimated, up_body), axis=1),
                                 np.sum(estimated*up_body, axis=1)))


def first_time(t, mask):
    indices = np.flatnonzero(mask)
    return float(t[indices[0]]) if indices.size else None


def evaluate(name, exe):
    t, wire, up, yaw = trajectories(name)
    cpp, cpu_us = run_firmware(exe, wire)
    ref = run_reference(wire)
    disagreement = attitude_distance(cpp[:, :4], ref[:, :4])
    db = np.linalg.norm(cpp[:, 4:7]-ref[:, 4:7], axis=1)
    tilt = inclination_error(cpp[:, :4], up)
    ref_tilt = inclination_error(ref[:, :4], up)
    rest = cpp[:, 7].astype(bool)
    ref_rest = ref[:, 7].astype(bool)
    results = dict(name=name, frames=len(t), accel_updates=len(t)//DECIMATION,
                   mean_step_us=cpu_us, max_reference_attitude_deg=float(max(disagreement)),
                   max_reference_attitude_time_s=float(t[np.argmax(disagreement)]),
                   max_reference_bias_rad_s=float(max(db)), max_reference_bias_time_s=float(t[np.argmax(db)]),
                   max_reference_bias_component_rad_s=float(np.max(abs(cpp[:, 4:7]-ref[:, 4:7]))),
                   max_truth_inclination_deg=float(max(tilt)), final_truth_inclination_deg=float(tilt[-1]),
                   max_reference_truth_inclination_deg=float(max(ref_tilt)),
                   max_quaternion_norm_error=float(np.max(abs(np.linalg.norm(cpp[:, :4], axis=1)-1))),
                   first_rest_cpp_s=first_time(t, rest), first_rest_reference_s=first_time(t, ref_rest),
                   rest_disagreement_frames=int(np.sum(rest != ref_rest)), checks=[])
    def check(metric, op, threshold, kind):
        value = results[metric]
        passes = value < threshold if op == "<" else value == threshold
        results["checks"].append(dict(name=metric, value=value, operator=op, limit=threshold,
                                      kind=kind, passed=bool(passes)))

    check("max_reference_attitude_deg", "<", 0.5, "reference_agreement")
    if name == "static_bias":
        results.update(final_bias_rad_s=cpp[-1, 4:7].tolist(), injected_bias_rad_s=BIAS.tolist(),
                       final_bias_truth_error_rad_s=float(np.linalg.norm(cpp[-1, 4:7] - BIAS)),
                       reference_final_bias_truth_error_rad_s=float(np.linalg.norm(ref[-1, 4:7] - BIAS)),
                       final_rest_detected=bool(rest[-1]))
        check("final_rest_detected", "==", True, "truth")
        check("rest_disagreement_frames", "==", 0, "reference_agreement")
        check("max_reference_bias_rad_s", "<", 0.002, "reference_agreement")
        check("final_bias_truth_error_rad_s", "<", 0.002, "truth")
    elif name == "tilt_sine":
        check("max_truth_inclination_deg", "<", 1.0, "truth")
    elif name == "yaw_spin_rest":
        w, x, y, z = unit(cpp[:, :4]).T
        heading = np.unwrap(np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
        results.update(max_truth_yaw_deg=float(np.max(abs(np.degrees(heading-yaw)))),
                       accumulated_yaw_deg=float(np.degrees(heading[-1])),
                       rest_flags_during_spin=int(np.sum(rest[(t > 1) & (t <= 3)])),
                       first_rest_after_spin_s=first_time(t, (t > 3) & rest))
        check("max_truth_yaw_deg", "<", 0.5, "truth")
        check("rest_flags_during_spin", "==", 0, "truth")
    elif name == "linear_accel_burst":
        results["peak_tilt_time_s"] = float(t[np.argmax(tilt)])
        # Settling is first time after the last out-of-band frame (0.5 deg).
        # The requested qualitative "rapid recovery" supplies no numeric deadline.
        over = np.flatnonzero((t >= 1.5) & (tilt >= 0.5))
        next_i = over[-1]+1 if over.size else np.searchsorted(t, 1.5)
        results["recovery_to_0_5_deg_after_burst_s"] = (float(t[next_i]-1.5) if next_i < len(t) else None)
        results["tilt_one_second_after_burst_deg"] = float(tilt[np.searchsorted(t, 2.5)])
        check("final_truth_inclination_deg", "<", 0.5, "truth")
    elif name == "initial_tilt_align":
        results["first_accel_truth_inclination_deg"] = float(tilt[DECIMATION-1])
        check("first_accel_truth_inclination_deg", "<", 0.5, "truth")
        check("final_truth_inclination_deg", "<", 0.5, "truth")
    results["status"] = "passed" if all(test["passed"] for test in results["checks"]) else "failed"
    return results


def probe_rest_boundary(exe):
    # One nonzero input axis makes the Kalman update at the transition observable.
    frames = REST_SAMPLES * DECIMATION
    wire = np.zeros((frames+DECIMATION, 6))
    wire[:, 2] = np.float32(GRAVITY)
    wire[:, 5] = np.float32(0.03)
    cpp, _ = run_firmware(exe, wire)
    ref = run_reference(wire)
    i = frames-1
    measurement = dict(min_rest_time_s=1.5, accel_updates=REST_SAMPLES,
                       cpp_rest=bool(cpp[i, 7]), reference_rest=bool(ref[i, 7]),
                       cpp_z_bias_rad_s=float(cpp[i, 6]), reference_z_bias_rad_s=float(ref[i, 6]),
                       cpp_rest_next_accel=bool(cpp[-1, 7]),
                       rest_disagreement_frames=int(np.count_nonzero(cpp[:, 7] != ref[:, 7])))
    measurement["passed"] = (not bool(cpp[i-1, 7]) and measurement["cpp_rest"]
                             and measurement["reference_rest"] and measurement["cpp_rest_next_accel"]
                             and measurement["rest_disagreement_frames"] == 0
                             and abs(measurement["cpp_z_bias_rad_s"] - measurement["reference_z_bias_rad_s"]) < 0.002)
    if measurement["passed"]:
        return measurement, None
    observed = (f"Frame {frames}: cpp rest={measurement['cpp_rest']}, bz={cpp[i, 6]:.8g} rad/s; "
                f"reference rest={measurement['reference_rest']}, bz={ref[i, 6]:.8g} rad/s.")
    return measurement, dict(module="VQF", case="static_bias", id="VQF-REST-TIME-ROUNDING",
        source="User_File/Middleware/Algorithm/Filter/VQF/alg_filter_vqf.cpp:205",
        input="Default initialization. Send gyro=(0,0,0.03) rad/s for 3000 frames; "
              "accel=(0,0,9.80665) every 8th frame, 375 updates in total.",
        expected="Continuous rest for 1.500 s sets rest=true and uses the rest bias observation.",
        observed=observed, minimal_probe=measurement)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runner", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    exe = args.runner.resolve()
    trajectories_results = [evaluate(name, exe) for name in DURATIONS]
    result = dict(reference="Laidig & Seel 2023, causal 6D, Algorithms 1-2, Appendix E",
                  paper="https://arxiv.org/pdf/2203.17024", gyro_dt_s=GYRO_DT,
                  accel_dt_s=ACC_DT, acceleration_first_frame=8, gravity_m_s2=GRAVITY, seed=SEED,
                  gyro_noise_std_rad_s=0.0002, accel_noise_std_m_s2=0.005,
                  configuration="Struct_VQF_Parameter defaults; no pre-roll or bias seed",
                  metrics="Full attitude distance modulo quaternion sign; bias vector Euclidean norm; inclination is gravity-axis angular error, independent of heading",
                  trajectories=trajectories_results, discovered_findings=[], design_limitations=[])
    probe, finding = probe_rest_boundary(exe)
    result["rest_boundary_probe"] = probe
    if finding is not None:
        result["discovered_findings"].append(finding)
    pulse = next(tr for tr in trajectories_results if tr["name"] == "linear_accel_burst")
    result["design_limitations"].append(dict(id="VQF-STARTUP-BURST", trajectory="linear_accel_burst",
        input="From reset, 2 kHz zero gyro; 250 Hz accel=(0,0,g), ax=2g over 1.000 <= t < 1.500 s",
        cpp_peak_deg=pulse["max_truth_inclination_deg"],
        reference_peak_deg=pulse["max_reference_truth_inclination_deg"],
        reason="The 2g pulse enters the 3 s startup running mean and tilts the estimated gravity direction. "
               "Peak physical inclination error is reported for both estimators."))
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    for tr in trajectories_results:
        failed = [c["name"] for c in tr["checks"] if not c["passed"]]
        print(f'{tr["name"]}: {tr["status"]}, {tr["frames"]} frames, '
              f'max reference attitude {tr["max_reference_attitude_deg"]:.8g} deg; failed {failed}')
    return int(finding is not None or any(tr["status"] != "passed" for tr in trajectories_results))


if __name__ == "__main__":
    raise SystemExit(main())
