"""Capture building blocks. Callers own motion, clock synchronization and devices."""

import json
import math
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4

import cv2
import numpy as np
from numpy.typing import NDArray

from .contract import (
    ARMS,
    CAPTURE_FORMAT,
    ROLES,
    check_frame_files,
    validate_capture_settings,
    write_json,
)
from .geometry import Cube, rigid_transform, timed_encoder_positions
from .kinematics import Kinematics


@dataclass(frozen=True)
class EncoderSample:
    """Measured source timestamp and joint-name-to-radians mapping."""

    timestamp_s: float
    positions_rad: dict[str, float]


@dataclass(frozen=True)
class Exposure:
    """A BGR exposure in the same verified clock domain as both encoders."""

    serial: str
    image_bgr: NDArray[np.uint8]
    requested_at_s: float
    timestamp_s: float
    received_at_s: float
    brackets: dict[str, tuple[EncoderSample, EncoderSample]]


def pair_encoders(exposure_s, brackets, joint_names, *, max_skew_s):
    """Interpolate named measured joints at the exposure, never extrapolate or assume a clock offset."""
    if not math.isfinite(exposure_s) or exposure_s <= 0 or not math.isfinite(max_skew_s) or max_skew_s <= 0:
        raise ValueError("invalid_encoder_exposure_or_skew_bound")
    if set(brackets) != set(ARMS) or set(joint_names) != set(ARMS):
        raise ValueError("encoder_brackets_and_joint_order_require_both_arms")
    positions, times, source_positions = {}, {}, {}
    for arm in ARMS:
        before, after = brackets[arm]
        t0, t1 = before.timestamp_s, after.timestamp_s
        if not (math.isfinite(t0) and math.isfinite(t1) and 0 < t0 <= exposure_s <= t1
                and max(exposure_s - t0, t1 - exposure_s) <= max_skew_s):
            raise ValueError(f"encoder_bracket_outside_time_bounds:{arm}")
        names = joint_names[arm]
        if not names or len(set(names)) != len(names):
            raise ValueError(f"invalid_encoder_joint_order:{arm}")
        try:
            q0 = np.array([before.positions_rad[n] for n in names], dtype=float)
            q1 = np.array([after.positions_rad[n] for n in names], dtype=float)
        except KeyError as error:
            raise ValueError(f"encoder_joint_missing:{arm}:{error.args[0]}") from error
        if q0.shape != (len(names),) or q1.shape != q0.shape or not np.isfinite([q0, q1]).all():
            raise ValueError(f"encoder_joint_positions_must_be_finite_scalars:{arm}")
        if (t0 == t1 and not np.array_equal(q0, q1)) or np.any(np.abs(q1 - q0) >= math.pi):
            raise ValueError(f"encoder_discontinuity_or_conflicting_equal_time_samples:{arm}")
        q = q0 if t0 == t1 else q0 + (q1 - q0) * ((exposure_s - t0) / (t1 - t0))
        positions[arm], times[arm], source_positions[arm] = q.tolist(), [t0, t1], [q0.tolist(), q1.tolist()]
    return {"source": "source_timestamped_encoders", "oracle": False, "timestamp_s": exposure_s,
            "positions_rad": positions, "source_times_by_arm": times, "source_positions_rad_by_arm": source_positions}


class CaptureWriter:
    """Write one new capture.v2 batch in planned order; rejected detections are retained."""

    def __init__(self, run, *, urdf, robot_arms, cameras, cube_bounds, embodiment, planned_arms,
                 max_skew_s, max_frame_age_s, pose_separation_rad, heldout_every=4):
        self.run = Path(run).resolve()
        self.plan = tuple(planned_arms)
        if set(self.plan) != set(ARMS):
            raise ValueError("capture_plan_must_include_both_arms")
        self.cameras = json.loads(json.dumps(cameras, allow_nan=False))
        if set(self.cameras) != set(ROLES):
            raise ValueError("camera_profiles_must_cover_three_roles")
        serials = {role: camera["serial"] for role, camera in self.cameras.items()}
        if any(not isinstance(v, str) or not v for v in serials.values()) or len(set(serials.values())) != len(ROLES):
            raise ValueError("camera_serials_must_be_distinct_nonempty_strings")
        for role, camera in self.cameras.items():
            k, distortion = np.asarray(camera["K"], dtype=float), np.asarray(camera["distortion"], dtype=float)
            if (k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
                    or distortion.ndim != 1 or len(distortion) not in (0, 4, 5, 8, 12, 14)
                    or not np.isfinite(distortion).all()):
                raise ValueError(f"invalid_opencv_camera_intrinsics:{role}")
            if "color_from_left_ir" in camera:
                rigid_transform(camera["color_from_left_ir"])
        if type(heldout_every) is not int or heldout_every < 2:
            raise ValueError("heldout_every_requires_integer_at_least_two")
        self.cube = Cube()
        snapshot = Path(urdf).read_bytes()
        self.config = {"format": CAPTURE_FORMAT, "capture_id": str(uuid4()), "robot_arms": robot_arms,
                       "kinematics_urdf_sha256": sha256(snapshot).hexdigest(), "cube": self.cube.model,
                       "cube_bounds": cube_bounds, "embodiment": embodiment, "cameras": serials,
                       "max_encoder_skew_s": max_skew_s, "max_frame_age_s": max_frame_age_s,
                       "pose_separation_rad": pose_separation_rad, "heldout_every": heldout_every}
        self.config = json.loads(json.dumps(self.config, allow_nan=False))
        validate_capture_settings(self.config)
        if any(size < mm / 1000 for size, mm in zip(self.config["cube_bounds"]["size"],
                                                   self.cube.model["dimensions_mm"], strict=True)):
            raise ValueError("measured_bounds_too_small_for_aprilcube")
        # Parse exactly the bytes that will be archived, before creating a visible batch.
        with TemporaryDirectory() as temp:
            frozen = Path(temp) / "kinematics.urdf"
            frozen.write_bytes(snapshot)
            self.kinematics = Kinematics(frozen, robot_arms)
        self.run.mkdir(parents=True, exist_ok=False)
        (self.run / "kinematics.urdf").write_bytes(snapshot)
        (self.run / "samples").mkdir()
        write_json(self.run / "config.json", self.config)
        self.sample_ids: list[str] = []

    def record_pair(self, arm, *, wrist: Exposure, fixed: Exposure):
        """Record one stopped pose. A false detection is evidence, not a dropped sample."""
        index = len(self.sample_ids)
        if index >= len(self.plan) or arm != self.plan[index]:
            raise ValueError(f"sample_does_not_match_capture_plan:{index}:{arm}")
        sample_id = f"{index + 1:06d}"
        frames = {}
        with TemporaryDirectory(dir=self.run) as temp:
            staged = Path(temp) / sample_id
            staged.mkdir()
            for role, e in ((arm + "_wrist", wrist), ("fixed", fixed)):
                try:
                    if e.serial != self.cameras[role]["serial"]:
                        raise ValueError("exposure_camera_serial_mismatch")
                    encoders = pair_encoders(e.timestamp_s, e.brackets, self.kinematics.joint_names,
                                             max_skew_s=self.config["max_encoder_skew_s"])
                    frame = {"camera": self.cameras[role], "timestamp_domain": "global_time",
                             "requested_at_s": e.requested_at_s, "timestamp_s": e.timestamp_s,
                             "received_at_s": e.received_at_s, "encoders": encoders}
                    timed_encoder_positions(frame, self.config)
                    image = e.image_bgr
                    if image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3 or not image.size:
                        raise ValueError("expected_nonempty_uint8_bgr_image")
                    if "resolution" in frame["camera"] and list(image.shape[:2][::-1]) != frame["camera"]["resolution"]:
                        raise ValueError("rgb_resolution_differs_from_camera_profile")
                    detection, overlay = self.cube.detect(image, frame["camera"])
                    for suffix, pixels in (("rgb", image), ("detected", overlay)):
                        if not cv2.imwrite(str(staged / f"{role}-{suffix}.png"), pixels):
                            raise OSError(f"image_write_failed:{suffix}")
                    frames[role] = {**frame, "detection": detection, "attachments": {"rgb": f"{role}-rgb.png",
                                                    "overlay": f"{role}-detected.png"}}
                except (KeyError, TypeError, ValueError, OSError, cv2.error) as error:
                    raise ValueError(f"sample:{sample_id}:{role}:{error}") from error
            write_json(staged / "sample.json", {"arm": arm, "frames": frames})
            staged.rename(self.run / "samples" / sample_id)
        self.sample_ids.append(sample_id)
        return {"sample_id": sample_id, "frames": {role: f["detection"] for role, f in frames.items()}}

    def finish(self):
        """Seal the batch only after recording every planned pair."""
        if len(self.sample_ids) != len(self.plan):
            raise ValueError(f"capture_plan_incomplete:{len(self.sample_ids)}/{len(self.plan)}")
        for sample_id in self.sample_ids:
            directory = self.run / "samples" / sample_id
            sample = json.loads((directory / "sample.json").read_text())
            for frame in sample["frames"].values():
                check_frame_files(directory, frame)
        receipt = {"state": "capture_complete", "capture_id": self.config["capture_id"],
                   "sample_ids": self.sample_ids.copy()}
        write_json(self.run / "session-result.json", receipt)
        return receipt
