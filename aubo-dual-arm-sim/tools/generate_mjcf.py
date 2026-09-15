"""Build the dual side-mounted scene from the Manipulator-Mujoco AUBO i5 MJCF.

The imported model supplies its visual/collision meshes and explicit link masses
and inertias.  The physical layout and i5H joint limits remain local project
configuration because the source model is an i5, not a factory i5H model.
"""

from __future__ import annotations

import copy
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "models" / "aubo_i5_mjcf" / "aubo_i5.xml"
OUT = ROOT / "models" / "mujoco" / "dual_i5h_side_mount.xml"
SOURCE_JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


def add_coordinate_axes(
    parent: ET.Element, prefix: str, length: float = 0.11, radius: float = 0.004
) -> None:
    """添加仅用于显示的局部 X/Y/Z 坐标轴，不产生质量或碰撞。"""
    ET.SubElement(
        parent,
        "site",
        name=f"{prefix}_axis_origin",
        type="sphere",
        size=f"{radius * 1.35:.10g}",
        rgba="0.95 0.95 0.95 1",
    )
    axes = (
        ("x", f"0 0 0 {length:.10g} 0 0", "1 0.08 0.08 1"),
        ("y", f"0 0 0 0 {length:.10g} 0", "0.08 1 0.08 1"),
        ("z", f"0 0 0 0 0 {length:.10g}", "0.12 0.38 1 1"),
    )
    for axis_name, fromto, color in axes:
        ET.SubElement(
            parent,
            "site",
            name=f"{prefix}_axis_{axis_name}",
            type="capsule",
            fromto=fromto,
            size=f"{radius:.10g}",
            rgba=color,
        )


def rpy_quat(rpy: list[float]) -> str:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return " ".join(f"{value:.10g}" for value in (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ))


def clone_arm(source_body: ET.Element, side: str, base: dict, limits_deg: list[list[float]]) -> ET.Element:
    """Prefix a source arm instance and apply the confirmed side-mount pose."""
    arm = copy.deepcopy(source_body)
    arm.set("name", f"{side}_base")
    arm.set("pos", " ".join(map(str, base["base_xyz"])))
    arm.set("quat", rpy_quat([math.radians(value) for value in base["base_rpy_deg"]]))
    joint_index = 0
    for element in arm.iter():
        if element.tag == "body" and element is not arm:
            element.set("name", f"{side}_{element.get('name')}")
        elif element.tag == "joint":
            if element.get("name") not in SOURCE_JOINTS:
                raise RuntimeError(f"Unexpected joint in source AUBO model: {element.get('name')}")
            lower, upper = (math.radians(value) for value in limits_deg[joint_index])
            element.set("name", f"{side}_j{joint_index + 1}")
            element.set("range", f"{lower:.10g} {upper:.10g}")
            element.set("damping", "8")
            joint_index += 1
        elif element.tag == "site":
            element.set("name", f"{side}_tcp" if element.get("name") == "eef_site" else f"{side}_{element.get('name')}")
    if joint_index != 6:
        raise RuntimeError(f"Expected six joints in source AUBO model, got {joint_index}")

    tcp_site_name = f"{side}_tcp"
    tcp_parent: ET.Element | None = None
    tcp_site: ET.Element | None = None
    for body in arm.iter("body"):
        for site in body.findall("site"):
            if site.get("name") == tcp_site_name:
                tcp_parent, tcp_site = body, site
                break
        if tcp_site is not None:
            break
    if tcp_parent is None or tcp_site is None:
        raise RuntimeError(f"Missing TCP site in {side} arm")
    axis_frame = ET.SubElement(
        tcp_parent,
        "body",
        name=f"{side}_tcp_axis_frame",
        pos=tcp_site.get("pos", "0 0 0"),
        quat=tcp_site.get("quat", "1 0 0 0"),
    )
    add_coordinate_axes(axis_frame, f"{side}_tcp")
    return arm


def add_fixture(worldbody: ET.Element, scene: dict, keepout_boxes: list[dict]) -> None:
    column_x, column_y = (value / 2 for value in scene["main_column_size_xy"])
    support_radius = scene["support_diameter"] / 2
    support_half = scene["support_arm_length"] / 2
    height = scene["main_column_height"]
    support_height = scene["support_height"]
    support_quat = rpy_quat([0.0, math.pi / 2, 0.0])
    ET.SubElement(worldbody, "geom", name="floor", type="plane", size="3 3 0.1", material="floor_checker")
    ET.SubElement(worldbody, "geom", name="main_column", type="box", pos=f"0 0 {height / 2:.10g}", size=f"{column_x:.10g} {column_y:.10g} {height / 2:.10g}", rgba="0.78 0.78 0.75 1")
    ET.SubElement(worldbody, "geom", name="left_support", type="cylinder", pos=f"{-column_x - support_half:.10g} 0 {support_height:.10g}", quat=support_quat, size=f"{support_radius:.10g} {support_half:.10g}", rgba="0.92 0.92 0.90 1")
    ET.SubElement(worldbody, "geom", name="right_support", type="cylinder", pos=f"{column_x + support_half:.10g} 0 {support_height:.10g}", quat=support_quat, size=f"{support_radius:.10g} {support_half:.10g}", rgba="0.92 0.92 0.90 1")
    ET.SubElement(worldbody, "geom", name="left_mount_plate", type="cylinder", pos=f"-0.3 0 {support_height:.10g}", quat=support_quat, size="0.15 0.012", rgba="0.85 0.85 0.83 1")
    ET.SubElement(worldbody, "geom", name="right_mount_plate", type="cylinder", pos=f"0.3 0 {support_height:.10g}", quat=support_quat, size="0.15 0.012", rgba="0.85 0.85 0.83 1")
    for box in keepout_boxes:
        ET.SubElement(
            worldbody,
            "geom",
            name=f"keepout_{box['name']}",
            type="box",
            pos=" ".join(map(str, box["center_xyz"])),
            size=" ".join(map(str, box["half_size_xyz"])),
            rgba="0.85 0.08 0.08 0.12",
            contype="0",
            conaffinity="0",
        )
    for side, color in (("left", "0.95 0.12 0.16 0.75"), ("right", "0.72 0.16 0.95 0.75")):
        target = ET.SubElement(worldbody, "body", name=f"{side}_target", mocap="true", pos="0 0 -1")
        ET.SubElement(target, "geom", name=f"{side}_target_marker", type="sphere", size="0.035", rgba=color, contype="0", conaffinity="0")
        ET.SubElement(target, "site", name=f"{side}_target_site", size="0.008", rgba=color)
        add_coordinate_axes(target, f"{side}_target", length=0.13, radius=0.0045)
    ET.SubElement(worldbody, "camera", name="overview", pos="0 -3.2 2.2", xyaxes="1 0 0 0 0.55 0.83")
    ET.SubElement(
        worldbody,
        "camera",
        name="front_view",
        pos="0 -3.4 1.42",
        xyaxes="1 0 0 0 0 1",
        fovy="42",
    )


def add_contact_exclusions(root: ET.Element) -> None:
    contact = ET.SubElement(root, "contact")
    link_pairs = (
        ("base", "shoulder_link"),
        ("shoulder_link", "upper_arm_link"),
        ("upper_arm_link", "forearm_link"),
        ("forearm_link", "wrist_1_link"),
        ("wrist_1_link", "wrist_2_link"),
        ("wrist_2_link", "wrist_3_link"),
    )
    for side in ("left", "right"):
        for parent, child in link_pairs:
            parent_name = f"{side}_{parent}" if parent != "base" else f"{side}_base"
            ET.SubElement(contact, "exclude", body1=parent_name, body2=f"{side}_{child}")


def add_actuators(root: ET.Element) -> None:
    actuator = ET.SubElement(root, "actuator")
    for side in ("left", "right"):
        for joint_index in range(1, 7):
            ET.SubElement(
                actuator,
                "position",
                name=f"{side}_act_j{joint_index}",
                joint=f"{side}_j{joint_index}",
                kp="2000",
                kv="160",
                ctrlrange="-6.2831853 6.2831853",
                forcelimited="true",
                forcerange="-300 300",
            )


def main() -> None:
    scene_config = json.loads((ROOT / "config" / "scene.json").read_text(encoding="utf-8"))
    source_root = ET.parse(SOURCE).getroot()
    source_body = source_root.find("worldbody/body")
    source_default = source_root.find("default")
    source_asset = source_root.find("asset")
    if source_body is None or source_default is None or source_asset is None:
        raise RuntimeError("Manipulator-Mujoco AUBO source model is incomplete")

    root = ET.Element("mujoco", model="dual_aubo_i5h_side_mount")
    ET.SubElement(root, "compiler", angle="radian", meshdir="../aubo_i5_mjcf/meshes", autolimits="true")
    ET.SubElement(root, "option", timestep="0.002", gravity="0 0 -9.81", integrator="implicitfast")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="1280", offheight="960")
    ET.SubElement(visual, "headlight", ambient="0.6 0.6 0.6", diffuse="0.7 0.7 0.7", specular="0.15 0.15 0.15")
    root.append(copy.deepcopy(source_default))

    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", type="skybox", builtin="gradient", rgb1="0.08 0.20 0.32", rgb2="0.015 0.05 0.10", width="512", height="512")
    ET.SubElement(asset, "texture", name="floor_checker", type="2d", builtin="checker", rgb1="0.025 0.10 0.19", rgb2="0.16 0.30 0.45", mark="edge", markrgb="0.37 0.50 0.64", width="512", height="512")
    ET.SubElement(asset, "material", name="floor_checker", texture="floor_checker", texrepeat="8 8", texuniform="true", reflectance="0.05")
    for source_asset_item in source_asset:
        asset.append(copy.deepcopy(source_asset_item))

    worldbody = ET.SubElement(root, "worldbody")
    add_fixture(worldbody, scene_config["scene"], scene_config["simulation_safety"]["tcp_keepout_boxes"])
    worldbody.append(clone_arm(source_body, "left", scene_config["robots"]["left"], scene_config["i5h_joint_limits_deg"]))
    worldbody.append(clone_arm(source_body, "right", scene_config["robots"]["right"], scene_config["i5h_joint_limits_deg"]))
    add_contact_exclusions(root)
    add_actuators(root)
    keyframe = ET.SubElement(root, "keyframe")
    ET.SubElement(keyframe, "key", name="home", qpos="0 0 0 0 0 0 0 0 0 0 0 0", ctrl="0 0 0 0 0 0 0 0 0 0 0 0")

    OUT.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(OUT, encoding="utf-8", xml_declaration=False)
    print(f"Wrote {OUT}")


if __name__ == "__main__":
    main()
