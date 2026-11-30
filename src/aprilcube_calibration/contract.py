"""On-disk contract shared by capture, solve and verify."""

import json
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
