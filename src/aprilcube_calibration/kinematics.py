"""Bind source-timed encoder vectors to two fixed-base URDF chains."""

import numpy as np
import yourdfpy

from .contract import ARMS, ROLES


def _mounts(urdf, mount_links):
    model = yourdfpy.URDF.load(str(urdf), load_meshes=False, build_collision_scene_graph=False)
    if set(mount_links) != set(ARMS):
        raise ValueError("robot_arms_must_define_left_and_right")
    by_child = {joint.child: joint for joint in model.joint_map.values()}
    if model.link_map.keys() - by_child.keys() != {model.base_link}:
        raise ValueError("kinematics_requires_single_urdf_root")
    chains = {}
    for arm, mount in mount_links.items():
        if mount not in model.link_map:
            raise ValueError(f"unknown_wrist_mount:{arm}:{mount}")
        chain, seen = [], set()
        link = mount
        while link != model.base_link:
            if link in seen or link not in by_child:
                raise ValueError(f"mount_not_connected_to_urdf_root:{arm}:{mount}")
            seen.add(link)
            joint = by_child[link]
            if joint.type != "fixed":
                if joint.type not in ("revolute", "continuous") or joint.mimic is not None:
                    raise ValueError(f"unsupported_mount_chain_joint:{arm}:{joint.name}")
                chain.append(joint.name)
            link = joint.parent
        if not chain:
            raise ValueError(f"wrist_mount_has_no_actuated_joints:{arm}")
        chains[arm] = chain[::-1]
    return model, chains


def _validate_independent(chains):
    if set(chains["left"]) & set(chains["right"]):
        raise ValueError("wrist_chains_share_actuated_joints")


def describe_urdf(urdf, mount_links):
    """Return the fixed root and base-to-mount joint names; no inference from vendor names."""
    model, chains = _mounts(urdf, mount_links)
    _validate_independent(chains)
    return {"world_link": model.base_link, "robot_arms": {
        arm: {"mount_link": mount_links[arm], "joint_names": chains[arm]} for arm in ARMS
    }}


class Kinematics:
    def __init__(self, urdf, arms):
        if not isinstance(arms, dict) or set(arms) != set(ARMS):
            raise ValueError("robot_arms_must_define_left_and_right")
        mount_links = {arm: arms[arm]["mount_link"] for arm in ARMS}
        self.model, chains = _mounts(urdf, mount_links)
        self.mount_frames = {"fixed": self.model.base_link} | {arm + "_wrist": mount_links[arm] for arm in ARMS}
        self.joint_names = {}
        for arm in ARMS:
            names = arms[arm]["joint_names"]
            if (not isinstance(names, list) or any(not isinstance(n, str) for n in names)
                    or len(set(names)) != len(names) or set(names) != set(chains[arm])):
                raise ValueError(f"encoder_joints_do_not_match_mount_chain:{arm}")
            self.joint_names[arm] = names.copy()
        _validate_independent(chains)

    def positions(self, by_arm):
        if not isinstance(by_arm, dict) or set(by_arm) != set(ARMS):
            raise ValueError("encoder_positions_must_define_left_and_right")
        result = {arm: np.asarray(by_arm[arm], dtype=float) for arm in ARMS}
        for arm, values in result.items():
            if values.shape != (len(self.joint_names[arm]),) or not np.isfinite(values).all():
                raise ValueError(f"encoder_positions_do_not_match_joint_order:{arm}")
        return result

    def world_from_mount(self, role, positions):
        self.model.update_cfg({name: value for arm in ARMS for name, value in
                               zip(self.joint_names[arm], positions[arm], strict=True)})
        return self.model.get_transform(self.mount_frames[role]).copy()

    def description(self):
        return {"mount_frames": {role: self.mount_frames[role] for role in ROLES},
                "joint_names": self.joint_names}
