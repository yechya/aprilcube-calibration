"""Synthetic example. No camera, ROS, external data, or robot commands."""

from hashlib import sha256
from shutil import copyfile
from uuid import uuid4

import cv2
import numpy as np
import yourdfpy
from scipy.spatial.transform import Rotation

from .contract import ARMS, CAPTURE_FORMAT, ROLES, write_json
from .geometry import Cube, solve, transform, verify

K = np.array([[650.0, 0, 320.0], [0, 650.0, 240.0], [0, 0, 1]])
DEMO_LIMITS = {"translation_mm": 1.0, "rotation_deg": 1.0, "reprojection_px": 1.0}


def look_at(center, target):
    z = target - center
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1])
    x /= np.linalg.norm(x)
    return transform(np.column_stack((x, np.cross(z, x), z)), center)


def write_urdf(path, fixture_name):
    six_axis = fixture_name == "six-axis"
    root = "cell_base" if six_axis else "world"
    parts = [f'<robot name="synthetic"><link name="{root}"/>']
    axes = ("0 0 1", "0 1 0", "1 0 0", "0 1 0", "0 0 1", "0 1 0", "1 0 0")
    local_names = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint",
                   "wrist_2_joint", "wrist_3_joint") if six_axis else tuple(f"joint{i}" for i in range(1, 8))
    bindings = {}
    for arm, y in zip(ARMS, (0.0, 0.575), strict=True):
        parent = root
        names = [f"{arm}_{name}" for name in local_names]
        mount = f"{arm}_tool0" if six_axis else f"{arm}_gripper_base"
        for i, (name, axis) in enumerate(zip(names, axes), 1):
            link = f"{arm}_link{i}"
            xyz = f"0 {y} 0.1" if i == 1 else "0.02 0 0.08"
            parts.append(f'<link name="{link}"/><joint name="{name}" type="revolute">'
                         f'<parent link="{parent}"/><child link="{link}"/><origin xyz="{xyz}"/>'
                         f'<axis xyz="{axis}"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>')
            parent = link
        parts.append(f'<link name="{mount}"/><joint name="{arm}_mount" type="fixed">'
                     f'<parent link="{parent}"/><child link="{mount}"/><origin xyz="0 0 0.05"/></joint>')
        bindings[arm] = {"mount_link": mount, "joint_names": names[::-1] if six_axis else names}
    path.write_text("\n".join([*parts, "</robot>"]))
    return bindings


def write_capture(run, cube, urdf, fk, bindings, mounts, center, seed, *, drifting=False, duplicate=False):
    run.mkdir()
    copyfile(urdf, run / "kinematics.urdf")
    capture_id = str(uuid4())
    write_json(run / "session-result.json", {"state": "capture_complete", "capture_id": capture_id,
               "sample_ids": [f"{arm}-{i:02d}" for arm in ARMS for i in range(9)]})
    write_json(run / "config.json", {
        "format": CAPTURE_FORMAT, "capture_id": capture_id,
        "kinematics_urdf_sha256": sha256(urdf.read_bytes()).hexdigest(), "pose_separation_rad": np.radians(0.2),
        "max_frame_age_s": 0.25, "max_encoder_skew_s": 0.02,
        "cube": cube.model, "heldout_every": 4, "embodiment": "synthetic_fixture", "robot_arms": bindings,
        "cube_bounds": {"center": center.tolist(), "size": [0.1] * 3}, "cameras": {r: r for r in ROLES},
    })
    rotation = Rotation.from_euler("z", seed / 10).as_matrix()
    rng = np.random.default_rng(seed)
    names = {arm: bindings[arm]["joint_names"] for arm in ARMS}
    for arm in ARMS:
        wrist = arm + "_wrist"
        for idx in range(9):
            q = {a: (rng.normal(0, 0.13, len(names[a])).tolist() if a == arm else [0.] * len(names[a]))
                 for a in ARMS}
            if duplicate:
                q[arm] = [idx * 1e-6] * len(names[arm])
            offset = [0, (-1)**idx * 0.07, 0] if drifting else np.zeros(3)
            world_from_cube = transform(rotation, center + offset)
            frames = {}
            for role in (wrist, "fixed"):
                world_from_camera = mounts[role]
                if role == wrist:
                    fk.update_cfg({name: value for a in ARMS for name, value in zip(names[a], q[a], strict=True)})
                    world_from_camera = fk.get_transform(bindings[arm]["mount_link"]) @ world_from_camera
                c = np.linalg.inv(world_from_camera) @ world_from_cube
                cube_from_camera = np.linalg.inv(c)
                visible = [xyz for xyz in cube.corners.values()
                           if xyz.mean(axis=0) @ (cube_from_camera[:3, 3] - xyz.mean(axis=0)) > 0]
                points = np.concatenate(visible)
                distortion = [0.] * 5
                pixels = cv2.projectPoints(points, Rotation.from_matrix(c[:3, :3]).as_rotvec(),
                                           c[:3, 3], K, np.asarray(distortion))[0].reshape(-1, 2)
                frames[role] = {
                    "timestamp_domain": "global_time", "timestamp_s": 1.5,
                    "requested_at_s": 1.49, "received_at_s": 1.51,
                    "camera": {"serial": role, "K": K.tolist(), "distortion": distortion,
                               "color_from_left_ir": np.eye(4).tolist()},
                    "encoders": {"source": "source_timestamped_encoders", "oracle": False,
                                 "timestamp_s": 1.5,
                                 "source_times_by_arm": {a: [1.495, 1.505] for a in ARMS}, "positions_rad": q},
                    "detection": {"valid": True, "camera_from_cube": c.tolist(),
                                  "object_points_m": points.tolist(), "image_points_px": pixels.tolist()},
                }
            sample = run / "samples" / f"{arm}-{idx:02d}"
            sample.mkdir(parents=True)
            write_json(sample / "sample.json", {"arm": arm, "frames": frames})


def fixture(out, fixture_name):
    cube = Cube()
    urdf = out / "synthetic.urdf"
    bindings = write_urdf(urdf, fixture_name)
    fk = yourdfpy.URDF.load(str(urdf), load_meshes=False)
    center = np.array([-0.5, 0.3, 0.3])
    mounts = {"fixed": look_at(np.array([-0.2, 0.3, 0.85]), center)}
    for arm in ARMS:
        role = arm + "_wrist"
        a = fk.get_transform(bindings[arm]["mount_link"])
        mounts[role] = np.linalg.inv(a) @ look_at(a[:3, 3] + [0.01, 0.02, 0.04], center)
    return cube, urdf, fk, bindings, mounts, center


def demo(out, fixture_name):
    out.mkdir(parents=True, exist_ok=False)
    cube, urdf, fk, bindings, mounts, center = fixture(out, fixture_name)
    train, test = out / "fit-a", out / "verify-b"
    write_capture(train, cube, urdf, fk, bindings, mounts, center, seed=3)
    write_capture(test, cube, urdf, fk, bindings, mounts, center + [0, 0.14, 0], seed=4)
    write_json(out / "ground-truth.synthetic.json", {role: pose.tolist() for role, pose in mounts.items()})
    fit = out / "extrinsics.json"
    solve(train, fit)
    return verify(test, fit, out / "verification.json", DEMO_LIMITS)
