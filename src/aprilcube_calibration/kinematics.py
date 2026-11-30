"""Bind source-timed encoder vectors to two fixed-base URDF chains."""

import numpy as np
import yourdfpy

from .contract import ARMS, ROLES


class Kinematics:
    def __init__(self, urdf, arms):
        self.model = yourdfpy.URDF.load(str(urdf), load_meshes=False, build_collision_scene_graph=False)
        if not isinstance(arms, dict) or set(arms) != set(ARMS):
            raise ValueError("robot_arms_must_define_left_and_right")
        by_child = {joint.child: joint for joint in self.model.joint_map.values()}
        roots = self.model.link_map.keys() - by_child.keys()
        if roots != {self.model.base_link}:
            raise ValueError("kinematics_requires_single_urdf_root")
        self.mount_frames = {"fixed": self.model.base_link}
        self.joint_names = {}
        for arm in ARMS:
            mount = arms[arm]["mount_link"]
            names = arms[arm]["joint_names"]
            if mount not in self.model.link_map:
                raise ValueError(f"unknown_wrist_mount:{arm}:{mount}")
            if not isinstance(names, list) or not names or any(not isinstance(n, str) for n in names):
                raise ValueError(f"joint_names_must_be_nonempty_string_list:{arm}")
            chain = set()
            link = mount
            seen = set()
            while link != self.model.base_link:
                if link in seen or link not in by_child:
                    raise ValueError(f"mount_not_connected_to_urdf_root:{arm}:{mount}")
                seen.add(link)
                joint = by_child[link]
                if joint.type != "fixed":
                    if joint.type not in ("revolute", "continuous") or joint.mimic is not None:
                        raise ValueError(f"unsupported_mount_chain_joint:{arm}:{joint.name}")
                    chain.add(joint.name)
                link = joint.parent
            if len(set(names)) != len(names) or set(names) != chain:
                raise ValueError(f"encoder_joints_do_not_match_mount_chain:{arm}")
            self.mount_frames[arm + "_wrist"] = mount
            self.joint_names[arm] = names
        if set(self.joint_names["left"]) & set(self.joint_names["right"]):
            raise ValueError("wrist_chains_share_actuated_joints")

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
