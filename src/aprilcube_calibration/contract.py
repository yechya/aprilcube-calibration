"""On-disk contract shared by capture, solve and verify."""

import json
import math
from pathlib import Path

CAPTURE_FORMAT = "aprilcube.capture.v2"
SOLUTION_FORMAT = "aprilcube.extrinsics.v2"
VERIFICATION_FORMAT = "aprilcube.verification.v2"
ROLES = ("left_wrist", "right_wrist", "fixed")
ARMS = ("left", "right")


def write_json(path, value):
    with Path(path).open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def validate_capture_settings(config):
    if not all(math.isfinite(config[key]) and config[key] > 0
               for key in ("max_frame_age_s", "max_encoder_skew_s", "pose_separation_rad")):
        raise ValueError("capture_time_and_pose_bounds_require_positive_finite_values")
    bounds = config["cube_bounds"]
    if (any(len(bounds[key]) != 3 or not all(math.isfinite(v) for v in bounds[key]) for key in ("center", "size"))
            or any(v <= 0 for v in bounds["size"])):
        raise ValueError("cube_bounds_require_finite_center_and_positive_size_m")


def check_frame_files(directory, frame):
    for key, name in frame.get("attachments", {}).items():
        path = Path(name)
        if path.name != name or not (directory / path).is_file():
            raise ValueError(f"missing_or_nonlocal_capture_attachment:{directory.name}:{key}:{path}")
