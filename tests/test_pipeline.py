"""Offline AprilCube detector and three-camera CLI regression; no devices or recorded run required."""

import json
import subprocess
import sys
from pathlib import Path
from shutil import copytree
from tempfile import TemporaryDirectory

import cv2
import numpy as np

from aprilcube_calibration.contract import ROLES, write_json
from aprilcube_calibration.demo import ARMS, K, fixture, write_capture
from aprilcube_calibration.geometry import Cube, pose_spread


def test_detector(cube, out):
    # Rectified orthogonal view of +X, drawn from the measured tag size and pitch.
    image = np.full((480, 640), 255, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    for i in range(9):
        y, x = 90 + 112 * (i // 3), 148 + 112 * (2 - i % 3)
        image[y:y + 97, x:x + 97] = cv2.aruco.generateImageMarker(dictionary, i, 97)
    detection, _ = cube.detect(cv2.cvtColor(image, cv2.COLOR_GRAY2BGR), {"K": K, "distortion": [0.] * 5})
    assert detection["valid"] and set(detection["marker_ids"]) == set(range(9)), detection
    assert detection["reprojection_rms_px"] < 0.6, detection["reprojection_rms_px"]
    assert not cube.detect(np.full((480, 640, 3), 255, np.uint8), {"K": K, "distortion": [0.] * 5})[0]["valid"]

    image_path, camera_path = out / "rgb.png", out / "camera.json"
    assert cv2.imwrite(str(image_path), image)
    write_json(camera_path, {"K": K.tolist(), "distortion": [0.] * 5})
    output = out / "detect"
    cli("detect", "--image", image_path, "--camera", camera_path, "--output", output)
    assert (output / "detected.png").is_file()
    assert set(json.loads((output / "detection.json").read_text())["marker_ids"]) == set(range(9))


def cli(*args, expected=0):
    command = [str(Path(sys.executable).with_name("aprilcube-calibration")), *map(str, args)]
    p = subprocess.run(command, text=True, capture_output=True, check=False)
    assert p.returncode == expected, p.stdout + p.stderr
    return p


def test_solve_verify(out):
    cube, urdf, fk, mounts, center = fixture(out)
    train, test = out / "train", out / "verify"
    write_capture(train, cube, urdf, fk, mounts, center, seed=3)
    write_capture(test, cube, urdf, fk, mounts, center + [0.0, 0.14, 0.0], seed=4)
    solution = out / "extrinsics.json"
    cli("solve", "--run", train, "--output", solution)
    fit = json.loads(solution.read_text())
    assert fit["optimizer"]["jacobian_rank"] == 24
    for role, key in zip(ROLES, ("left_gripper_from_left_camera", "right_gripper_from_right_camera",
                                "world_from_third_camera"), strict=True):
        errors = pose_spread([np.asarray(fit[key])], mounts[role])
        assert max(map(max, errors.values())) < 1e-5, errors
    assert {r["role"] for r in fit["reprojection"] if r["split"] == "heldout"} == set(ROLES)
    limits = ("--max-translation-mm", "1", "--max-rotation-deg", "1", "--max-reprojection-px", "1")
    report = out / "verification.json"
    cli("verify", "--run", test, "--solution", solution, "--output", report, *limits)
    assert json.loads(report.read_text())["status"] == "cross_view_passed_requires_physical_check"
    moved_bounds = json.loads((test / "config.json").read_text())
    moved_bounds["cube_bounds"] = json.loads((train / "config.json").read_text())["cube_bounds"]
    (test / "config.json").write_text(json.dumps(moved_bounds))
    p = cli("verify", "--run", test, "--solution", solution, "--output", out / "overlapping-bounds.json",
            *limits, expected=1)
    assert "verification_requires_nonoverlapping_measured_cube_placement" in p.stderr
    moved_bounds["cube_bounds"] = {"center": (center + [0.0, 0.14, 0.0]).tolist(), "size": [0.1] * 3}
    (test / "config.json").write_text(json.dumps(moved_bounds))
    p = cli("verify", "--run", train, "--solution", solution, "--output", out / "same.json", *limits, expected=1)
    assert "verification_requires_separate_capture" in p.stderr
    relocated_train = out / "relocated"
    copytree(train, relocated_train)
    p = cli("verify", "--run", relocated_train, "--solution", solution, "--output", out / "copy.json",
            *limits, expected=1)
    assert "verification_requires_separate_capture" in p.stderr
    config_path = test / "config.json"
    original_config = config_path.read_text()
    alt = json.loads(original_config)
    alt["capture_id"] = fit["capture_id"].upper()
    receipt_path = test / "session-result.json"
    original_receipt = receipt_path.read_text()
    receipt = json.loads(original_receipt)
    receipt["capture_id"] = fit["capture_id"]
    receipt_path.write_text(json.dumps(receipt))
    config_path.write_text(json.dumps(alt))
    p = cli("verify", "--run", test, "--solution", solution, "--output", out / "alternate-id.json", *limits,
            expected=1)
    assert "verification_requires_separate_capture" in p.stderr
    config_path.write_text(original_config)
    receipt_path.write_text(original_receipt)
    snapshot = test / "kinematics.urdf"
    saved = snapshot.read_bytes()
    snapshot.write_bytes(saved + b"\n")
    p = cli("verify", "--run", test, "--solution", solution, "--output", out / "changed-urdf.json",
            *limits, expected=1)
    assert "capture_kinematics_snapshot_changed" in p.stderr
    snapshot.write_bytes(saved)
    fit["world_from_third_camera"][0][3] += 0.02
    bad = out / "bad.json"
    write_json(bad, fit)
    report = out / "failed.json"
    cli("verify", "--run", test, "--solution", bad, "--output", report, *limits, expected=1)
    assert json.loads(report.read_text())["status"] == "cross_view_failed"

    drifting = out / "drifting"
    write_capture(drifting, cube, urdf, fk, mounts, center + [0., 0.14, 0.], seed=4, drifting=True)
    wide_limits = ("--max-translation-mm", "200", "--max-rotation-deg", "180", "--max-reprojection-px", "500")
    report = out / "drift.json"
    cli("verify", "--run", drifting, "--solution", solution, "--output", report, *wide_limits, expected=1)
    actual = json.loads(report.read_text())
    assert actual["status"] == "cross_view_failed"
    assert all(not any(pair["cube_center_in_measured_bounds"].values()) for pair in actual["comparisons"])

    duplicate = out / "duplicate"
    write_capture(duplicate, cube, urdf, fk, mounts, center + [0., 0.14, 0.], seed=4, duplicate=True)
    p = cli("verify", "--run", duplicate, "--solution", solution, "--output", out / "duplicate.json", *limits,
            expected=1)
    assert "verification_needs_two_distinct_valid_paired_poses_per_arm" in p.stderr

    # An unpaired fixed image is still evidence that the target moved inside its box.
    path = test / "samples/left-08/sample.json"
    sample = json.loads(path.read_text())
    sample["frames"]["left_wrist"]["detection"] = {"valid": False, "reason": "occluded"}
    sample["frames"]["fixed"]["detection"]["camera_from_cube"][0][3] += 0.020
    path.write_text(json.dumps(sample))
    report = out / "unpaired_fixed.json"
    cli("verify", "--run", test, "--solution", solution, "--output", report, *limits, expected=1)
    assert max(json.loads(report.read_text())["fixed_cube_stability_from_first_valid_frame"]["translation_mm"]) > 19

    saved = path.read_text()
    path.unlink()
    p = cli("verify", "--run", test, "--solution", solution, "--output", out / "deleted.json", *limits, expected=1)
    assert "capture_sample_list_differs_from_completion_receipt" in p.stderr
    sample = json.loads(saved)
    sample["frames"]["fixed"].pop("encoders")
    path.write_text(json.dumps(sample))
    p = cli("verify", "--run", test, "--solution", solution, "--output", out / "unpaired.json", *limits, expected=1)
    assert "source_timestamped_real_encoders_required" in p.stderr
    sample = json.loads(saved)
    sample["frames"]["fixed"]["encoders"]["source_times_by_arm"]["left"][0] = 1.0
    path.write_text(json.dumps(sample))
    p = cli("verify", "--run", test, "--solution", solution, "--output", out / "bad-stamp.json", *limits, expected=1)
    assert "capture_encoder_exposure_pair_outside_time_bounds" in p.stderr

    # Dropping the duplicate wrist detection must not allow its fixed image to leak into holdout.
    original = json.loads((train / "samples/left-00/sample.json").read_text())
    for arm in ARMS:
        for index in (3, 7):
            path = train / "samples" / f"{arm}-{index:02d}" / "sample.json"
            sample = json.loads(path.read_text())
            if (arm, index) == ("left", 7):
                frame = sample["frames"]["left_wrist"]
                q = original["frames"]["left_wrist"]["encoders"]["positions_rad"]["left"]
                frame["encoders"]["positions_rad"]["left"] = [j + 0.0008 for j in q]
                frame["detection"] = {"valid": False, "reason": "occluded"}
            else:
                sample["frames"]["fixed"]["detection"] = {"valid": False, "reason": "occluded"}
            path.write_text(json.dumps(sample))
    p = cli("solve", "--run", train, "--output", out / "contaminated.json", expected=1)
    assert "need_two_training_and_one_heldout_fixed_view" in p.stderr


if __name__ == "__main__":
    cube = Cube()
    with TemporaryDirectory() as tmp:
        test_detector(cube, Path(tmp))
        test_solve_verify(Path(tmp))
    print("AprilCube detection, three extrinsics, held-out fit, independent acceptance and negative cases passed")
