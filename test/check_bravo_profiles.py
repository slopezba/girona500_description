#!/usr/bin/env python3
"""Check both Bravo profiles from source. Run with the ROS 2 environment sourced."""

from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
import yaml


ROOT = Path(__file__).resolve().parents[1]
ROBOT = "girona500"
MANAGER = f"/{ROBOT}/bravo/controller"
CONTROLLER = f"{MANAGER}/task_priority_controller"


def expand(path, **mappings):
    return ET.fromstring(xacro.process_file(str(ROOT / path), mappings=mappings).toxml())


def check_task_priority(profile, params, links, joints):
    arms = ("bravo_left", "bravo_right") if profile == "dual" else ("bravo",)
    arm_joints = [[f"{ROBOT}/{arm}/joint{i}" for i in range(1, 7)] for arm in arms]
    ordered_joints = [name for arm in arm_joints for name in arm]
    dofs = len(ordered_joints) + 6

    assert params["left_arm_joints"] == arm_joints[0]
    if profile == "dual":
        assert params["right_arm_joints"] == arm_joints[1]
    else:
        # Humble needs the controller's default empty string array.
        assert "right_arm_joints" not in params
    assert params["left_tip_frame"] == f"{ROBOT}/{arms[0]}/tool"
    assert params["right_tip_frame"] == f"{ROBOT}/{arms[-1]}/tool"
    # The localization stack publishes the external world frame.
    assert params["world_frame"] == "world_ned"
    assert params["robot_description_source_node"] == f"/{ROBOT}/robot_state_publisher"
    assert params["navigator_topic"] == f"/{ROBOT}/navigator/navigation"
    assert params["base_command_topic"] == f"/{ROBOT}/controller/body_velocity/setpoint"
    for key, value in params.items():
        field = key.rsplit(".", 1)[-1]
        if (field == "frame_id" or field.endswith("_frame")) and key != "world_frame":
            assert value in links, (profile, key, value)
        if field in {"joint_names", "left_arm_joints", "right_arm_joints"}:
            assert set(value) <= joints.keys(), (profile, key, set(value) - joints.keys())

    tasks = set(params["task_ids"])
    assert tasks == {key.split(".")[1] for key in params if key.endswith(".plugin")}
    for key in ("dof_weights", "velocity_limits", "tasks.robot_nominal.gain",
                "tasks.robot_nominal.activation"):
        assert len(params[key]) == dofs, (profile, key)
    assert set(params["tasks.robot_nominal.sync_tasks"]) <= tasks

    lower = params["tasks.joint_limits.lower_limits"]
    upper = params["tasks.joint_limits.upper_limits"]
    assert len(lower) == len(upper) == len(ordered_joints)
    for i, name in enumerate(ordered_joints):
        limit = joints[name].find("limit")
        assert float(limit.get("lower")) < lower[i] < upper[i] < float(limit.get("upper"))
        assert params["velocity_limits"][i + 6] == float(limit.get("velocity"))

    for i, side in enumerate(("left", "right")[:len(arms)]):
        prefix = f"tasks.{side}_arm_nominal."
        assert params[prefix + "joint_names"] == arm_joints[i]
        assert len(params[prefix + "target"]) == len(params[prefix + "gain"]) == 6
        prefix = f"tasks.{side}_joint_trajectory."
        assert params[prefix + "joint_names"] == arm_joints[i]
        assert len(params[prefix + "gain"]) == len(params[prefix + "goal_tolerance"]) == 6

    if profile == "dual":
        assert params["tasks.ee_plan_relative_pose.joint_names"] == ordered_joints
        assert params["tasks.ee_plan_relative_pose.lower_limits"] == lower
        assert params["tasks.ee_plan_relative_pose.upper_limits"] == upper
    else:
        assert all(not task.startswith(("right_", "bimanual_", "EndEffectors_"))
                   and task != "ee_plan_relative_pose" for task in tasks)


def check_semantics(path, links, joints, floating_base):
    srdf = expand(path, floating_base=str(floating_base).lower())
    assert srdf.get("name") == ROBOT
    groups = {group.get("name") for group in srdf.findall("group")}
    virtual_joints = {joint.get("name") for joint in srdf.findall("virtual_joint")}
    assert bool(virtual_joints) == floating_base
    for element in srdf.iter():
        for key in ("base_link", "tip_link", "parent_link", "child_link", "link1", "link2"):
            if key in element.attrib:
                assert element.attrib[key] in links, (path, key, element.attrib[key])
    for joint in srdf.findall(".//joint") + srdf.findall("passive_joint"):
        assert joint.get("name") in joints.keys() | virtual_joints
    return groups


def main():
    yaml_paths = sorted(ROOT.glob("**/*.yaml")) + sorted(ROOT.glob("config/*.rviz"))
    documents = {path.relative_to(ROOT).as_posix(): yaml.safe_load(path.read_text())
                 for path in yaml_paths}
    tp_node = "task_priority_controller"
    for profile, suffix in (("dual", ""), ("single", "_single_bravo")):
        bringup = documents[f"config/bringup_description{suffix}.yaml"]
        description = bringup["description"]
        assert description["arms"]["controllers"][-1] == tp_node
        urdf = expand(description["xacro"], robot_name=ROBOT)
        links = {link.get("name") for link in urdf.findall("link")}
        joints = {joint.get("name"): joint for joint in urdf.findall("joint")}

        control = documents[bringup["ros2_control"]["params"]]
        manager = control[f"{MANAGER}/controller_manager"]["ros__parameters"]
        assert manager[tp_node]["type"] == "task_priority_kinematic_control/TaskPriorityController"
        params = control[CONTROLLER]["ros__parameters"]
        check_task_priority(profile, params, links, joints)

        gcs = bringup["gcs"]
        assert gcs["moveit"] and gcs["moveit_package"] == "girona500_description"
        groups = check_semantics(gcs["srdf"], links, joints, floating_base=False)
        floating_groups = check_semantics(gcs["srdf"], links, joints, floating_base=True)
        for key in ("joint_limits", "joint_limits_real", "kinematics", "ompl_planning",
                    "planning_pipelines"):
            filename = gcs[key] if key in gcs else f"{key}.yaml"
            assert f"{gcs['moveit_dir']}/{filename}" in documents
        displays = documents[gcs["rviz"]["config"]]["Visualization Manager"]["Displays"]
        motion_planning = next(d for d in displays if d["Class"] == "moveit_rviz_plugin/MotionPlanning")
        group = motion_planning["Planning Request"]["Planning Group"]
        assert group in groups and f"base_{group}" in floating_groups
        assert motion_planning["Planning Scene Topic"] == f"/{ROBOT}/moveit/monitored_planning_scene"
        print(f"{profile}: URDF, task priority parameters, fixed/floating SRDF and RViz checked")
    print(f"Loaded {len(documents)} YAML documents")


if __name__ == "__main__":
    main()
