"""Exercise device-independent ingestion with source-stamped test drivers and rendered tags."""

import json
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np

from aprilcube_calibration.api import (
    CaptureWriter,
    EncoderSample,
    Exposure,
    check_capture,
    describe_urdf,
    pair_encoders,
    verify,
)
from aprilcube_calibration.contract import ARMS, ROLES
from aprilcube_calibration.demo import DEMO_LIMITS, K, demo, write_urdf


def refused(call, reason):
    try:
        call()
    except ValueError as error:
        assert reason in str(error), error
    else:
        raise AssertionError(f"should refuse: {reason}")


def target_image():
    gray = np.full((480, 640), 255, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    for i in range(9):
        y, x = 90 + 112 * (i // 3), 148 + 112 * (2 - i % 3)
        gray[y:y + 97, x:x + 97] = cv2.aruco.generateImageMarker(dictionary, i, 97)
    return np.asarray(cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR), dtype=np.uint8)


def run_case(out, fixture):
    out.mkdir()
    urdf = out / "fixture.urdf"
    bindings = write_urdf(urdf, fixture)
    description = describe_urdf(urdf, {arm: value["mount_link"] for arm, value in bindings.items()})
    assert description["world_link"] == ("cell_base" if fixture == "six-axis" else "world")
    for arm in ARMS:
        declared = bindings[arm]["joint_names"]
        assert description["robot_arms"][arm]["joint_names"] == (declared[::-1] if fixture == "six-axis" else declared)
    names = {arm: bindings[arm]["joint_names"] for arm in ARMS}
    brackets = {arm: (EncoderSample(10.0, {n: float(i) for i, n in enumerate(names[arm])}),
                      EncoderSample(10.125, {n: i + 0.5 for i, n in enumerate(names[arm])})) for arm in ARMS}
    paired = pair_encoders(10.0625, brackets, names, max_skew_s=0.125)
    assert paired["positions_rad"]["left"] == [i + 0.25 for i in range(len(names["left"]))]
    refused(lambda: pair_encoders(10.5, brackets, names, max_skew_s=1), "encoder_bracket_outside_time_bounds:left")
    wrap = {**brackets, "left": (brackets["left"][0], EncoderSample(10.125, {n: -4. for n in names["left"]}))}
    refused(lambda: pair_encoders(10.0625, wrap, names, max_skew_s=0.125), "encoder_discontinuity")

    rgb = target_image()
    profiles = {role: {"serial": role, "K": K.tolist(), "distortion": [0.] * 5, "resolution": [640, 480]}
                for role in ROLES}
    run = out / "batch"
    writer = CaptureWriter(run, urdf=urdf, robot_arms=bindings, cameras=profiles, embodiment=fixture,
                           planned_arms=ARMS, cube_bounds={"center": [0., 0., 0.5], "size": [0.1] * 3},
                           max_skew_s=0.125, max_frame_age_s=0.125, pose_separation_rad=0.01)
    fixed = Exposure("fixed", rgb, 10.0, 10.0625, 10.125, brackets)
    left, right = replace(fixed, serial="left_wrist"), replace(fixed, serial="right_wrist")
    refused(writer.finish, "capture_plan_incomplete:0/2")
    bad = replace(fixed, timestamp_s=10.5)
    refused(lambda: writer.record_pair("left", wrist=left, fixed=bad), "sample:000001:fixed:encoder_bracket")
    refused(lambda: writer.record_pair("left", wrist=right, fixed=fixed), "exposure_camera_serial_mismatch")
    assert not list((run / "samples").iterdir()) and not (run / "session-result.json").exists()
    pair = writer.record_pair("left", wrist=left, fixed=fixed)
    assert all(d["valid"] and d["faces"] == ["+X"] for d in pair["frames"].values()), pair
    refused(writer.finish, "capture_plan_incomplete:1/2")
    blank = replace(right, image_bgr=np.full_like(rgb, 255))
    assert writer.record_pair("right", wrist=blank, fixed=fixed)["frames"]["right_wrist"]["valid"] is False
    rgb_path = run / "samples/000001/fixed-rgb.png"
    rgb_bytes = rgb_path.read_bytes()
    rgb_path.unlink()
    refused(writer.finish, "missing_or_nonlocal_capture_attachment:000001:rgb")
    assert not (run / "session-result.json").exists()
    rgb_path.write_bytes(rgb_bytes)
    assert writer.finish()["sample_ids"] == ["000001", "000002"]
    summary = check_capture(run)
    assert not summary["ready"] and summary["views"]["fixed"]["single_face"] == 2
    assert summary["rejected"][0]["role"] == "right_wrist"
    assert not check_capture(run, "verify")["ready"]
    sample = json.loads((run / "samples/000001/sample.json").read_text())
    assert sample["frames"]["fixed"]["encoders"]["source_positions_rad_by_arm"]["left"][0][0] == 0.
    rgb_path.unlink()
    refused(lambda: check_capture(run), "missing_or_nonlocal_capture_attachment:000001:rgb")
    refused(lambda: verify(run, "unused", "unused", {}), "verification_requires_translation")


def test_one_command(out):
    fixture = out / "fixture"
    assert demo(fixture, "six-axis")["status"] == "cross_view_passed_requires_physical_check"
    config = out / "session.json"
    config.write_text(json.dumps({"fit_run": "fixture/fit-a", "verify_run": "fixture/verify-b", "limits": DEMO_LIMITS}))
    cli = [sys.executable, "-B", "-m", "aprilcube_calibration"]
    result = out / "result"
    cmd = [*cli, "pipeline", "--config", str(config)]
    p = subprocess.run([*cmd, "--output", str(result)], check=False, capture_output=True, text=True)
    assert p.returncode == 0, p.stdout + p.stderr
    assert set(json.loads((result / "pipeline.json").read_text())["outputs"]) == {
        "fit_check", "verify_check", "extrinsics", "verification"
    }
    bad_config = out / "invalid.json"
    bad_config.write_text(json.dumps({"limits": {**DEMO_LIMITS, "translation_mm": None}}))
    invalid = out / "invalid"
    p = subprocess.run([*cli, "pipeline", "--config", str(bad_config), "--output", str(invalid)],
                       check=False, capture_output=True, text=True)
    assert p.returncode == 1 and json.loads((invalid / "pipeline.json").read_text())["stage"] == "configure"
    # A missing observation must stop before any fit, leave an error report, and return a nonzero exit.
    next((fixture / "verify-b/samples").glob("*/sample.json")).unlink()
    failed = out / "failed"
    p = subprocess.run([*cmd, "--output", str(failed)], check=False, capture_output=True, text=True)
    assert p.returncode == 1, p.stdout + p.stderr
    report = json.loads((failed / "pipeline.json").read_text())
    assert report["stage"] == "check_verify" and "capture_sample_list_differs" in report["error"]
    assert not (failed / "extrinsics.json").exists()


if __name__ == "__main__":
    cv2.setNumThreads(1)
    with TemporaryDirectory() as temp:
        for fixture in ("six-axis", "seven-axis"):
            run_case(Path(temp) / fixture, fixture)
        test_one_command(Path(temp))
    print("Agent API: both URDF mappings, measured interpolation, RGB records, and fail-closed ingestion passed")
