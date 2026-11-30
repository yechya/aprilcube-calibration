"""On-disk contract shared by capture, solve and verify."""

import json
from pathlib import Path

CAPTURE_FORMAT = "aprilcube.capture.v1"
SOLUTION_FORMAT = "aprilcube.extrinsics.v1"
VERIFICATION_FORMAT = "aprilcube.verification.v1"
ROLES = ("left_wrist", "right_wrist", "fixed")
MOUNTS = {role: role.replace("_wrist", "_gripper_base") for role in ROLES[:2]} | {"fixed": "world"}


def write_json(path, value):
    with Path(path).open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")
