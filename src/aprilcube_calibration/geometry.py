"""AprilCube observations and three-camera extrinsics. All lengths are metres."""

import json
from hashlib import sha256
from numbers import Real
from pathlib import Path
from uuid import UUID

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .contract import (
    ARMS,
    CAPTURE_FORMAT,
    ROLES,
    SOLUTION_FORMAT,
    VERIFICATION_FORMAT,
    check_frame_files,
    validate_capture_settings,
    write_json,
)
from .kinematics import Kinematics


def rigid_transform(value):
    pose = np.asarray(value, dtype=float)
    if (pose.shape != (4, 4) or not np.isfinite(pose).all()
            or not np.allclose(pose[3], [0, 0, 0, 1], rtol=0, atol=1e-7)
            or not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), rtol=0, atol=1e-7)
            or not np.isclose(np.linalg.det(pose[:3, :3]), 1, rtol=0, atol=1e-7)):
        raise ValueError("expected_rigid_4x4_transform")
    return pose


def transform(rotation, translation):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = np.asarray(translation).reshape(3)
    return result


def pack(matrix):
    return np.r_[Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]]


def unpack(vector):
    return transform(Rotation.from_rotvec(vector[:3]).as_matrix(), vector[3:])


def mean_pose(poses):
    return transform(
        Rotation.from_matrix(np.asarray(poses)[:, :3, :3]).mean().as_matrix(),
        np.mean(np.asarray(poses)[:, :3, 3], axis=0),
    )


def pose_spread(poses, reference):
    delta = [np.linalg.inv(reference) @ pose for pose in poses]
    return {
        "translation_mm": [float(np.linalg.norm(p[:3, 3]) * 1000) for p in delta],
        "rotation_deg": [float(np.degrees(Rotation.from_matrix(p[:3, :3]).magnitude())) for p in delta],
    }


CUBE_PATH = Path(__file__).with_name("aprilcube_88mm.json")


def marker_faces(ids):
    """Visible cube faces for the bundled six groups of nine tag IDs."""
    labels = ("+X", "-X", "+Y", "-Y", "+Z", "-Z")
    return sorted({labels[i // 9] for i in ids if 0 <= i < 54})


class Cube:
    def __init__(self):
        self.model = json.loads(CUBE_PATH.read_text())
        self.corners = {int(i): np.asarray(xyz) / 1000 for i, xyz in self.model["marker_corners_mm"].items()}
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.model["dictionary"]))
        self.detector = cv2.aruco.ArucoDetector(dictionary)

    def detect(self, image, camera):
        corners, ids, _ = self.detector.detectMarkers(image)
        overlay = image.copy()
        matches = {} if ids is None else {
            int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners, strict=True) if i in self.corners
        }
        result = {"valid": False, "marker_ids": list(matches), "corner_count": 4 * len(matches), "faces": marker_faces(matches)}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(overlay, corners, ids)
        if len(matches) < 2:
            return {**result, "reason": "need_two_cube_markers"}, overlay
        points = np.concatenate([self.corners[i] for i in matches])
        pixels = np.concatenate(list(matches.values())).astype(float)
        k, distortion = np.asarray(camera["K"]), np.asarray(camera["distortion"])
        ok, rvec, tvec = cv2.solvePnP(points, pixels, k, distortion)
        if not ok or np.any((points @ cv2.Rodrigues(rvec)[0].T + tvec.ravel())[:, 2] <= 0):
            return {**result, "reason": "pnp_failed_or_behind_camera"}, overlay
        projected = cv2.projectPoints(points, rvec, tvec, k, distortion)[0].reshape(-1, 2)
        rms = float(np.sqrt(np.mean(np.sum((projected - pixels)**2, axis=1))))
        result["reprojection_rms_px"] = rms
        # Existing AprilCube intake gate; this is not an extrinsics acceptance threshold.
        if not np.isfinite(rms) or rms > 3.0:
            return {**result, "reason": "cube_pnp_rms_above_3_px"}, overlay
        cv2.drawFrameAxes(overlay, k, distortion, rvec, tvec, min(self.model["dimensions_mm"]) / 4000)
        return {
            **result,
            "valid": True,
            "object_points_m": points.tolist(),
            "image_points_px": pixels.tolist(),
            "camera_from_cube": transform(cv2.Rodrigues(rvec)[0], tvec).tolist(),
        }, overlay


def timed_encoder_positions(frame, config):
    encoders = frame.get("encoders", {})
    if encoders.get("source") not in ("source_timestamped_encoders", "interpolated_official_ros2_source_stamps") \
            or encoders.get("oracle") is not False:
        raise ValueError("source_timestamped_real_encoders_required")
    exposure, start, end = (float(frame[key]) for key in ("timestamp_s", "requested_at_s", "received_at_s"))
    stamps = np.asarray([encoders["source_times_by_arm"][side] for side in ARMS], dtype=float)
    if (frame["timestamp_domain"] not in ("global_time", "timestamp_domain.global_time")
            or encoders["timestamp_s"] != exposure or not 0 < start <= exposure <= end
            or end - exposure > config["max_frame_age_s"] or stamps.shape != (2, 2)
            or not np.isfinite(stamps).all() or not np.all(stamps[:, 0] <= exposure)
            or not np.all(exposure <= stamps[:, 1]) or np.max(np.abs(stamps - exposure)) > config["max_encoder_skew_s"]):
        raise ValueError("capture_encoder_exposure_pair_outside_time_bounds")
    return encoders["positions_rad"]


def read_capture(run):
    run = Path(run).resolve()
    config = json.loads((run / "config.json").read_text())
    if config.get("format") != CAPTURE_FORMAT or UUID(config["capture_id"]).version != 4:
        raise ValueError("unsupported_capture_format_or_id")
    if config.get("cube") != json.loads(CUBE_PATH.read_text()):
        raise ValueError("run_requires_recorded_aprilcube_88mm_geometry")
    session = json.loads((run / "session-result.json").read_text())
    if session["state"] != "capture_complete":
        raise ValueError("run_not_capture_complete:" + str(run))
    paths = sorted((run / "samples").glob("*/sample.json"))
    if UUID(session["capture_id"]) != UUID(config["capture_id"]) or not paths or (
        [path.parent.name for path in paths] != sorted(session["sample_ids"])
    ):
        raise ValueError("capture_sample_list_differs_from_completion_receipt")
    validate_capture_settings(config)
    urdf = run / "kinematics.urdf"
    digest = sha256(urdf.read_bytes()).hexdigest()
    if digest != config["kinematics_urdf_sha256"]:
        raise ValueError("capture_kinematics_snapshot_changed")
    fk = Kinematics(urdf, config["robot_arms"])
    config["kinematics"] = fk.description()
    samples, rejected, profiles = [], [], {}
    for path in paths:
        sample = json.loads(path.read_text())
        wrist = sample["arm"] + "_wrist"
        if wrist not in ROLES[:2] or set(sample["frames"]) != {wrist, "fixed"}:
            raise ValueError("sample_requires_moving_wrist_and_fixed:" + str(path))
        for role, frame in sample["frames"].items():
            check_frame_files(path.parent, frame)
            camera = frame["camera"]
            if camera["serial"] != config["cameras"][role] or profiles.setdefault(role, camera) != camera:
                raise ValueError("sample_camera_profile_mismatch:" + role)
            detection = frame["detection"]
            row = {**frame, "sample": path.parent.name, "role": role}
            q = fk.positions(timed_encoder_positions(frame, config))
            if role != "fixed":
                row["moving_arm_q"] = tuple(q[sample["arm"]])
                if detection["valid"]:
                    row["world_from_mount"] = fk.world_from_mount(role, q)
            if not detection["valid"]:
                rejected.append({"sample": row["sample"], "role": role, "reason": detection["reason"],
                                 "moving_arm_q": row.get("moving_arm_q")})
                continue
            samples.append(row)
    return run, config, digest, samples, rejected, profiles


def reproject(camera_from_cube, row):
    c, d, camera = camera_from_cube, row["detection"], row["camera"]
    points = np.asarray(d["object_points_m"])
    pixels = cv2.projectPoints(points, Rotation.from_matrix(c[:3, :3]).as_rotvec(), c[:3, 3],
                              np.asarray(camera["K"]), np.asarray(camera["distortion"]))[0].reshape(-1, 2)
    return pixels - np.asarray(d["image_points_px"])


def distinct_wrist_samples(rows, tolerance):
    """Motion smaller than the shared stationary encoder range is not a new pose."""
    distinct = []
    for row in rows:
        if not any(np.allclose(row["moving_arm_q"], accepted["moving_arm_q"], atol=tolerance, rtol=0)
                   for accepted in distinct):
            distinct.append(row)
    return distinct


def fit_rows(config, samples, rejected):
    training, heldout, diagnostics = [], [], {}
    heldout_every = config.get("heldout_every", 5)
    if type(heldout_every) is not int or heldout_every < 2:
        raise ValueError("heldout_every_requires_integer_at_least_two")
    heldout_ids, duplicate_ids = set(), set()
    for role in ROLES[:2]:
        arm = role.removesuffix("_wrist")
        rows = [s for s in samples if s["role"] == role]
        rejected_wrist = [s for s in rejected if s["role"] == role]
        # Prefer a usable wrist frame, but a failed marker detection still belongs to a joint pose.
        all_wrist = [*rows, *rejected_wrist]
        representatives = {s["sample"] for s in distinct_wrist_samples(all_wrist, config["pose_separation_rad"])}
        distinct = [s for s in rows if s["sample"] in representatives]
        if len(distinct) < 8:
            raise ValueError(f"{arm}:need_at_least_8_valid_distinct_pose_samples;got={len(distinct)}")
        sample_ids = sorted(s["sample"] for s in all_wrist)
        duplicates = set(sample_ids) - representatives
        duplicate_ids.update(duplicates)
        arm_heldout = {sample for i, sample in enumerate(sample_ids) if not (i + 1) % heldout_every}
        heldout_ids.update(arm_heldout)
        train = [s for s in distinct if s["sample"] not in arm_heldout]
        hold = [s for s in distinct if s["sample"] in arm_heldout]
        if len(train) < 6 or not hold:
            raise ValueError(f"{arm}:need_six_distinct_training_and_one_heldout_pose")
        g = [s["world_from_mount"] for s in train]
        rotations = np.array([Rotation.from_matrix(g[0][:3, :3].T @ p[:3, :3]).as_rotvec() for p in g[1:]])
        singular = np.linalg.svd(rotations, compute_uv=False)
        if np.linalg.matrix_rank(rotations) < 2:
            raise ValueError(f"{arm}:hand_eye_unobservable_need_rotation_about_nonparallel_axes")
        diagnostics[arm] = {
            "training_samples": [s["sample"] for s in train],
            "heldout_samples": [s["sample"] for s in hold],
            "duplicate_pose_samples": sorted(duplicates),
            "rotation_singular_values_rad": singular.tolist(),
        }
        training.extend(train)
        heldout.extend(hold)
    fixed = [s for s in samples if s["role"] == "fixed" and s["sample"] not in duplicate_ids]
    fixed_train = [s for s in fixed if s["sample"] not in heldout_ids]
    fixed_hold = [s for s in fixed if s["sample"] in heldout_ids]
    if len(fixed_train) < 2 or not fixed_hold:
        raise ValueError("need_two_training_and_one_heldout_fixed_view")
    training.extend(fixed_train)
    heldout.extend(fixed_hold)
    return training, heldout, diagnostics, fixed


def solve(run, output):
    run, config, digest, samples, rejected, profiles = read_capture(run)
    training, heldout, diagnostics, fixed = fit_rows(config, samples, rejected)
    initial, cube_poses = {}, []
    for arm in ARMS:
        train = [row for row in training if row["role"] == arm + "_wrist"]
        g = [row["world_from_mount"] for row in train]
        c = [np.asarray(row["detection"]["camera_from_cube"]) for row in train]
        r, t = cv2.calibrateHandEye(
            [p[:3, :3] for p in g],
            [p[:3, 3] for p in g],
            [p[:3, :3] for p in c],
            [p[:3, 3] for p in c],
            method=cv2.CALIB_HAND_EYE_PARK,
        )
        x = transform(r, t)
        if not np.isfinite(x).all() or not np.allclose(r.T @ r, np.eye(3), atol=1e-5):
            raise ValueError(f"{arm}:hand_eye_solver_invalid")
        initial[arm] = x
        cube_poses.extend(a @ x @ b for a, b in zip(g, c, strict=True))
    z = mean_pose(cube_poses)
    h = mean_pose([z @ np.linalg.inv(s["detection"]["camera_from_cube"])
                   for s in training if s["role"] == "fixed"])
    start = np.concatenate([pack(initial["left"]), pack(initial["right"]), pack(z), pack(h)])

    def matrices(parameters):
        return [unpack(parameters[i : i + 6]) for i in range(0, 24, 6)]

    def predicted(parameters, row):
        left, right, cube, head = matrices(parameters)
        if row["role"] == "fixed":
            return np.linalg.inv(head) @ cube
        x = left if row["role"] == "left_wrist" else right
        return np.linalg.inv(np.asarray(row["world_from_mount"]) @ x) @ cube

    def residual(parameters, rows):
        return np.concatenate([reproject(predicted(parameters, row), row).ravel() for row in rows])

    fit = least_squares(residual, start, args=(training,), max_nfev=300)
    if not fit.success or not np.isfinite(fit.x).all():
        raise RuntimeError("joint_refinement_failed:" + fit.message)
    rank = int(np.linalg.matrix_rank(fit.jac))
    if rank < 24:
        raise ValueError(f"joint_refinement_rank_deficient:{rank}/24")
    left, right, cube, head = matrices(fit.x)
    errors = []
    for split, rows in (("training", training), ("heldout", heldout)):
        for row in rows:
            c = predicted(fit.x, row)
            points = np.asarray(row["detection"]["object_points_m"])
            if np.any((points @ c[:3, :3].T + c[:3, 3])[:, 2] <= 0):
                raise ValueError("refined_cube_behind_camera")
            e = reproject(c, row)
            errors.append(
                {
                    "sample": row["sample"],
                    "role": row["role"],
                    "split": split,
                    "rms_px": float(np.sqrt(np.mean(np.sum(e**2, axis=1)))),
                    "max_px": float(np.linalg.norm(e, axis=1).max()),
                }
            )
    for arm, x in (("left", left), ("right", right)):
        poses = [
            np.asarray(s["world_from_mount"]) @ x @ s["detection"]["camera_from_cube"]
            for s in samples
            if s["role"] == arm + "_wrist"
        ]
        diagnostics[arm]["cube_pose_residuals"] = pose_spread(poses, cube)
    mounts = dict(zip(ROLES, (left, right, head), strict=True))
    result = {
        "format": SOLUTION_FORMAT,
        "capture_id": config["capture_id"],
        "status": "candidate_requires_physical_validation",
        "units": "metres_radians",
        "transform_convention": "A_from_B maps column vectors in B into A; camera=RGB optical",
        "kinematics": config["kinematics"],
        "mount_from_color": {role: pose.tolist() for role, pose in mounts.items()},
        "world_from_cube": cube.tolist(),
        "mount_from_left_ir": {role: (pose @ rigid_transform(profiles[role]["color_from_left_ir"])).tolist()
                               for role, pose in mounts.items() if "color_from_left_ir" in profiles[role]},
        "camera_profiles": profiles,
        "fixed_camera_cube_stability": pose_spread(
            [np.asarray(s["detection"]["camera_from_cube"]) for s in fixed], np.linalg.inv(head) @ cube
        ),
        "diagnostics": diagnostics,
        "reprojection": errors,
        "rejected_detections": rejected,
        "optimizer": {
            "message": fit.message,
            "evaluations": fit.nfev,
            "jacobian_rank": rank,
            "jacobian_singular_values": np.linalg.svd(fit.jac, compute_uv=False).tolist(),
        },
        "cube": config["cube"],
        "cube_bounds": config["cube_bounds"],
        "cameras": config["cameras"],
        "run": str(run.resolve()),
        "embodiment": config["embodiment"],
        "kinematics_urdf_sha256": digest,
    }
    write_json(output, result)
    return result


def paired_rows(rows, tolerance):
    fixed_ids = {row["sample"] for row in rows if row["role"] == "fixed"}
    paired = {role: [row for row in rows if row["role"] == role and row["sample"] in fixed_ids]
              for role in ROLES[:2]}
    return paired, {role: len(distinct_wrist_samples(group, tolerance)) for role, group in paired.items()}


def check_capture(run, purpose="fit"):
    """Read-only readiness and rejection evidence, without optimizing or passing acceptance."""
    run, config, _, rows, rejected, _ = read_capture(run)
    _, paired = paired_rows(rows, config["pose_separation_rad"])
    if purpose not in ("fit", "verify"):
        raise ValueError("purpose_must_be_fit_or_verify")
    result = {"run": str(run), "capture_id": config["capture_id"], "purpose": purpose,
              "views": {}, "distinct_paired_poses": paired, "rejected": rejected, "issues": []}
    for role in ROLES:
        dr = [r["detection"] for r in rows if r["role"] == role]
        faces = [marker_faces(d["marker_ids"]) for d in dr if "marker_ids" in d]
        result["views"][role] = {"valid": len(dr), "single_face": sum(len(f) == 1 for f in faces),
                                 "multi_face": sum(len(f) >= 2 for f in faces), "unknown_faces": len(dr) - len(faces)}
    try:
        if purpose == "fit":
            train, held, diagnostics, _ = fit_rows(config, rows, rejected)
            result["fit"] = diagnostics
            for role in ROLES:
                result["views"][role].update(training=sum(r["role"] == role for r in train),
                                               heldout=sum(r["role"] == role for r in held))
        elif min(paired.values()) < 2:
            raise ValueError("verification_needs_two_distinct_valid_paired_poses_per_arm")
    except ValueError as error:
        result["issues"].append(str(error))
    result["ready"] = not result["issues"]
    return result


def validate_limits(limits):
    if set(limits) != {"translation_mm", "rotation_deg", "reprojection_px"}:
        raise ValueError("verification_requires_translation_rotation_and_reprojection_limits")
    if not all(isinstance(v, Real) and not isinstance(v, bool) and np.isfinite(float(v)) and float(v) > 0
               for v in limits.values()):
        raise ValueError("verification_limits_require_positive_finite_values")


def verify(run, solution, output, limits):
    """Test frozen extrinsics on a second, independently placed stationary cube."""
    validate_limits(limits)
    source = Path(solution).resolve()
    data = source.read_bytes()
    fit = json.loads(data)
    run, config, digest, rows, rejected, profiles = read_capture(run)
    if fit.get("format") != SOLUTION_FORMAT:
        raise ValueError("unsupported_extrinsics_format")
    if UUID(config["capture_id"]) == UUID(fit["capture_id"]):
        raise ValueError("verification_requires_separate_capture")
    if (digest != fit["kinematics_urdf_sha256"] or config["kinematics"] != fit["kinematics"]
            or profiles != fit["camera_profiles"]):
        raise ValueError("verification_requires_same_kinematics_and_camera_profiles")
    # A changed path (or a new filename) is not evidence that the target was moved.
    a, b = config["cube_bounds"], fit["cube_bounds"]
    if not np.any(np.abs(np.subtract(a["center"], b["center"])) > np.add(a["size"], b["size"]) / 2):
        raise ValueError("verification_requires_nonoverlapping_measured_cube_placement")
    mounts = {role: rigid_transform(fit["mount_from_color"][role]) for role in ROLES}
    fixed_by_sample = {row["sample"]: row for row in rows if row["role"] == "fixed"}
    fixed_poses = {sample: mounts["fixed"] @ row["detection"]["camera_from_cube"]
                   for sample, row in fixed_by_sample.items()}
    cube_poses = {role: [] for role in ROLES[:2]} | {"fixed": list(fixed_poses.values())}
    paired, counts = paired_rows(rows, config["pose_separation_rad"])
    if min(counts.values()) < 2:
        raise ValueError("verification_needs_two_distinct_valid_paired_poses_per_arm")
    comparisons = []
    for wrist in (r for group in paired.values() for r in group):
        role = wrist["role"]
        fixed = fixed_by_sample[wrist["sample"]]
        world_from_wrist = wrist["world_from_mount"] @ mounts[role]
        cube_fixed = fixed_poses[wrist["sample"]]
        cube_wrist = world_from_wrist @ wrist["detection"]["camera_from_cube"]
        cube_poses[role].append(cube_wrist)
        discrepancy = pose_spread([cube_wrist], cube_fixed)
        comparisons.append({
            "sample": wrist["sample"], "pair": [role, "fixed"],
            "cube_centers_world_m": {role: cube_wrist[:3, 3].tolist(), "fixed": cube_fixed[:3, 3].tolist()},
            **{key: values[0] for key, values in discrepancy.items()},
            "cross_reprojection_rms_px": {
                role: float(np.sqrt(np.mean(np.sum(reproject(np.linalg.inv(world_from_wrist) @ cube_fixed, wrist)**2, axis=1)))),
                "fixed": float(np.sqrt(np.mean(np.sum(reproject(np.linalg.inv(mounts["fixed"]) @ cube_wrist, fixed)**2, axis=1)))),
            },
        })
    mean_poses = {role: mean_pose(poses) for role, poses in cube_poses.items()}
    wrists = {key: values[0] for key, values in pose_spread([mean_poses["left_wrist"]], mean_poses["right_wrist"]).items()}
    fixed_stability = pose_spread(cube_poses["fixed"], cube_poses["fixed"][0])
    checks = {
        key: max(wrists[key], *fixed_stability[key], *(row[key] for row in comparisons))
        for key in ("translation_mm", "rotation_deg")
    }
    checks["reprojection_px"] = max(max(row["cross_reprojection_rms_px"].values()) for row in comparisons)

    def within(center, bounds):
        return bool(np.all(np.abs(np.subtract(center, bounds["center"])) <= np.asarray(bounds["size"]) / 2))

    for row in comparisons:
        row["cube_center_in_measured_bounds"] = {
            role: within(center, a) for role, center in row["cube_centers_world_m"].items()
        }
    fixed_stability["samples"] = list(fixed_poses)
    fixed_stability["cube_center_in_measured_bounds"] = [within(pose[:3, 3], a) for pose in fixed_poses.values()]
    train_center_matches = within(np.asarray(fit["world_from_cube"])[:3, 3], b)
    passed = (
        train_center_matches
        and all(all(row["cube_center_in_measured_bounds"].values()) for row in comparisons)
        and all(fixed_stability["cube_center_in_measured_bounds"])
        and all(checks[key] <= limit for key, limit in limits.items())
    )
    report = {
        "format": VERIFICATION_FORMAT,
        "capture_id": config["capture_id"],
        "fit_capture_id": fit["capture_id"],
        "status": "cross_view_passed_requires_physical_check" if passed else "cross_view_failed",
        "run": str(run), "solution": str(source), "solution_sha256": sha256(data).hexdigest(),
        "limits": limits, "observed_max": checks, "comparisons": comparisons, "left_vs_right_mean_cube": wrists,
        "training_cube_center_in_measured_bounds": train_center_matches,
        "fixed_cube_stability_from_first_valid_frame": fixed_stability,
        "world_from_cube_by_role": {role: pose.tolist() for role, pose in mean_poses.items()},
        "rejected_detections": rejected,
    }
    write_json(output, report)
    return report
