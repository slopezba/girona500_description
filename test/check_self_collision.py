#!/usr/bin/env python3
"""Check configured Bravo capsule-plane clearances with the ROS 2 environment sourced."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from urdf_parser_py.urdf import URDF
import xacro
import yaml


ROOT = Path(__file__).resolve().parents[1]
ROBOT = "girona500"
CONTROLLER = f"/{ROBOT}/bravo/controller/task_priority_controller"
PREFIX = "tasks.self_collision_avoidance."
ZERO = [0.0] * 6
DEPLOY = [0, 0.7853, -0.7853, 0, -1.57, 0]
FOLDED = [0, -1.4, 1.4, 0, -0.3, 0]
POSES = {
    "dual": {
        "nominal": (
            [0.433, 0.330, -0.348, 0.917, -1.455, -0.050],
            [-1.124, 0.520, -0.481, -0.842, -1.525, 1.602],
        ),
        "zip tie bimanual": (
            [0.62639, 0.51761, 0.46579, 1.67728, -1.72909, -2.54574],
            [-0.54985, 0.52768, 0.43379, -1.63622, -1.66420, -0.61239],
        ),
        "zip tie single-hand": (
            [-0.27793, 1.28372, -0.47465, -0.89799, -0.99203, -0.96922],
            [-0.02886, 1.01311, -0.93515, -0.20446, -1.49445, -1.55498],
        ),
    },
    "single": {"zip tie grasp": ([0, 1.02335, -0.96293, 0, -1.51037, -1.5708],)},
}


def load_urdf(profile):
    document = xacro.process_file(
        str(ROOT / "urdf/girona500_dual_bravo.urdf.xacro"),
        mappings={"robot_name": ROBOT, "arms": profile},
    )
    root = ET.fromstring(document.toxml())
    # Strip extensions that urdf_parser_py does not recognize.
    root.attrib.pop("family", None)
    for link in root.findall("link"):
        link.attrib.pop("tf_type", None)
    for element in root.findall("ros2_control"):
        root.remove(element)
    return URDF.from_xml_string(ET.tostring(root, encoding="unicode"))


def rotation(axis, angle):
    axis = np.asarray(axis) / np.linalg.norm(axis)
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * cross + (1 - np.cos(angle)) * (cross @ cross)


def forward_kinematics(model, base_frame, frames, positions):
    transforms = {base_frame: np.eye(4)}

    def transform(frame):
        if frame not in transforms:
            joint_name, parent = model.parent_map[frame]
            joint = model.joint_map[joint_name]
            local = np.eye(4)
            if joint.origin is not None:
                roll, pitch, yaw = joint.origin.rpy
                local[:3, :3] = (rotation([0, 0, 1], yaw)
                                 @ rotation([0, 1, 0], pitch)
                                 @ rotation([1, 0, 0], roll))
                local[:3, 3] = joint.origin.xyz
            if joint.type in ("revolute", "continuous"):
                local[:3, :3] = local[:3, :3] @ rotation(joint.axis, positions[joint_name])
            elif joint.type != "fixed":
                raise ValueError(f"Unexpected {joint.type} joint in FK chain: {joint_name}")
            transforms[frame] = transform(parent) @ local
        return transforms[frame]

    return {frame: transform(frame) for frame in frames}


def plane_clearance(start, end, radius, plane):
    # Match the controller's clipping against radius-expanded tangent bounds.
    normal = "xyz".index(plane["normal_axis"])
    direction = end - start
    tangent = [axis for axis in range(3) if axis != normal]
    lower, upper = 0.0, 1.0
    for axis, minimum, maximum in zip(tangent, plane["bounds_min"], plane["bounds_max"]):
        minimum -= radius
        maximum += radius
        if direction[axis] == 0:
            if not minimum <= start[axis] <= maximum:
                return np.inf
            continue
        entry, exit_ = sorted(((minimum - start[axis]) / direction[axis],
                               (maximum - start[axis]) / direction[axis]))
        lower, upper = max(lower, entry), min(upper, exit_)
        if lower > upper:
            return np.inf
    sign = {"positive": 1, "negative": -1}[plane["allowed_side"]]
    nearest = lower if sign * direction[normal] >= 0 else upper
    return sign * (start[normal] + nearest * direction[normal] - plane["position"]) - radius


def check_profile(profile):
    path = ROOT / f"config/ros2_control_params_{profile}_bravo.yaml"
    params = yaml.safe_load(path.read_text())[CONTROLLER]["ros__parameters"]
    collision = {key[len(PREFIX):]: value for key, value in params.items()
                 if key.startswith(PREFIX)}
    safe = collision["safe_distance"]
    capsules = {
        name: tuple(collision[f"capsules.{name}.{field}"]
                    for field in ("start_frame", "end_frame", "radius"))
        for name in collision["capsule_names"]
    }
    planes = {
        name: {key.removeprefix(f"planes.{name}."): value for key, value in collision.items()
               if key.startswith(f"planes.{name}.")}
        for name in collision["plane_names"]
    }
    frames = {frame for start, end, _ in capsules.values() for frame in (start, end)}
    frames.update(plane["reference_frame"] for plane in planes.values())
    model = load_urdf(profile)
    assert frames <= model.link_map.keys(), frames - model.link_map.keys()

    arms = [params["left_arm_joints"]]
    if profile == "dual":
        arms.append(params["right_arm_joints"])
    poses = {"zero": [ZERO] * len(arms), "deploy": [DEPLOY] * len(arms),
             **POSES[profile], "folded": [FOLDED] * len(arms)}
    print(f"{profile} (safe distance {safe:.3f} m)")
    for pose, joint_values in poses.items():
        positions = {
            joint: value
            for arm, angles in zip(arms, joint_values, strict=True)
            for joint, value in zip(arm, angles, strict=True)
        }
        transforms = forward_kinematics(model, params["base_frame"], frames, positions)
        clearances = {}
        for plane_name, plane in planes.items():
            reference = transforms[plane["reference_frame"]]
            for name in plane.get("checked_capsules", capsules):
                start, end, radius = capsules[name]
                points = [(transforms[frame][:3, 3] - reference[:3, 3]) @ reference[:3, :3]
                          for frame in (start, end)]
                clearances[plane_name, name] = plane_clearance(*points, radius, plane)

        pair = min(clearances, key=clearances.get)
        minimum = clearances[pair]
        print(f"  {pose}: {minimum:+.4f} m ({', '.join(pair)})")
        if pose == "folded":
            assert minimum < safe, (profile, pose, clearances)
        else:
            violations = {pair: value for pair, value in clearances.items() if value < safe}
            assert not violations, (profile, pose, violations)


if __name__ == "__main__":
    for layout in POSES:
        check_profile(layout)
