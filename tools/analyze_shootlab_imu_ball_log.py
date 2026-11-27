"""Analyze ShootLab deployment logs for IMU consistency and ball-observation modes."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from common.logger import Logger


def quaternion_euler_deg(quaternions: np.ndarray) -> np.ndarray:
    quaternions = quaternions / np.linalg.norm(quaternions, axis=1, keepdims=True)
    w, x, y, z = quaternions.T
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.rad2deg(np.stack([roll, pitch, yaw], axis=1))


def quaternion_step_angle_deg(quaternions: np.ndarray) -> np.ndarray:
    dots = np.abs(np.sum(quaternions[1:] * quaternions[:-1], axis=1))
    return np.rad2deg(2.0 * np.arccos(np.clip(dots, -1.0, 1.0)))


def select_interval(data: dict, start_s: float, end_s: float | None) -> np.ndarray:
    times = data["time_s"]
    mask = times >= start_s
    if end_s is not None:
        mask &= times <= end_s
    if np.count_nonzero(mask) < 2:
        raise ValueError("Selected interval contains fewer than two samples")
    return mask


def summarize_log(path: Path, start_s: float, end_s: float | None) -> dict:
    data = Logger.load(str(path))
    mask = select_interval(data, start_s, end_s)
    times = data["time_s"][mask]
    quaternions = data["pelvis_quat_w"][mask]
    gyro = data["root_ang_vel_b"][mask]
    euler = quaternion_euler_deg(quaternions)
    unwrapped = np.unwrap(np.deg2rad(euler), axis=0)
    duration_s = max(float(times[-1] - times[0]), 1e-9)
    drift_deg_per_min = []
    for axis in range(3):
        slope = np.polyfit(times - times[0], unwrapped[:, axis], 1)[0]
        drift_deg_per_min.append(float(np.rad2deg(slope) * 60.0))

    step_dt = np.diff(times)
    step_angle = quaternion_step_angle_deg(quaternions)
    gyro_angle = np.linalg.norm(gyro[1:], axis=1) * step_dt
    finite = np.isfinite(gyro_angle) & np.isfinite(step_angle)
    residual = step_angle[finite] - np.rad2deg(gyro_angle[finite])

    result = {
        "log": str(path),
        "duration_s": duration_s,
        "samples": int(np.count_nonzero(mask)),
        "quaternion_norm_max_error": float(
            np.max(np.abs(np.linalg.norm(quaternions, axis=1) - 1.0))
        ),
        "roll_pitch_yaw_mean_deg": np.mean(euler, axis=0).tolist(),
        "roll_pitch_yaw_std_deg": np.std(euler, axis=0).tolist(),
        "roll_pitch_yaw_drift_deg_per_min": drift_deg_per_min,
        "step_angle_mean_deg": float(np.mean(step_angle)),
        "step_angle_p95_deg": float(np.quantile(step_angle, 0.95)),
        "gyro_minus_quaternion_step_mean_deg": float(np.mean(residual)),
        "gyro_minus_quaternion_step_p95_abs_deg": float(np.quantile(np.abs(residual), 0.95)),
    }
    if "imu_accel" in data:
        result["imu_accel_mean_mps2"] = np.mean(data["imu_accel"][mask], axis=0).tolist()
    if "imu_rpy" in data:
        result["firmware_rpy_mean_deg"] = np.rad2deg(
            np.mean(data["imu_rpy"][mask], axis=0)
        ).tolist()
    if "imu_temperature_c" in data:
        temperature = data["imu_temperature_c"][mask]
        result["temperature_c"] = {
            "min": float(np.min(temperature)),
            "mean": float(np.mean(temperature)),
            "max": float(np.max(temperature)),
        }
    if "ball_sample_age_s" in data:
        age = data["ball_sample_age_s"][mask]
        age = age[age > 0.0]
        if age.size:
            result["ball_sample_age_s"] = {
                "mean": float(np.mean(age)),
                "p95": float(np.quantile(age, 0.95)),
                "max": float(np.max(age)),
            }
    if "debug_ball_pos_b_policy" in data:
        policy_ball = data["debug_ball_pos_b_policy"][mask]
        body_hold = data["debug_ball_pos_b_body_hold"][mask]
        raw_ball = data["debug_ball_pos_b_raw"][mask]
        result["policy_vs_body_hold_mean_m"] = float(
            np.mean(np.linalg.norm(policy_ball - body_hold, axis=1))
        )
        result["policy_vs_body_hold_p95_m"] = float(
            np.quantile(np.linalg.norm(policy_ball - body_hold, axis=1), 0.95)
        )
        valid_raw = np.linalg.norm(raw_ball, axis=1) > 1e-6
        if np.any(valid_raw):
            result["policy_vs_raw_mean_m"] = float(
                np.mean(np.linalg.norm(policy_ball[valid_raw] - raw_ball[valid_raw], axis=1))
            )
    if "ball_obs_mode" in data:
        result["ball_obs_mode"] = (
            "rotation_hold"
            if float(np.median(data["ball_obs_mode"][mask])) > 0.5
            else "body_hold"
        )
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--start-s", type=float, default=0.0)
    parser.add_argument("--end-s", type=float, default=None)
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()

    results = [
        summarize_log(path, start_s=args.start_s, end_s=args.end_s)
        for path in args.logs
    ]
    text = json.dumps(results, indent=2)
    print(text)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + "\n")


if __name__ == "__main__":
    main()
