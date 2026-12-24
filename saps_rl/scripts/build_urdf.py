#!/usr/bin/env python3
"""Expand saps_robot.xacro into a standalone saps_robot.urdf for Isaac Sim / Isaac Lab."""

from __future__ import annotations

import copy
import math
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path

XACRO_NS = "http://ros.org/wiki/xacro"
ET.register_namespace("xacro", XACRO_NS)

REPO_ROOT = Path(__file__).resolve().parents[2]
XACRO_PATH = REPO_ROOT / "saps_ws" / "src" / "saps_bringup" / "urdf" / "saps_robot.xacro"
BRINGUP_DIR = REPO_ROOT / "saps_ws" / "src" / "saps_bringup"
OUT_URDF_PATH = REPO_ROOT / "saps_rl" / "assets" / "saps_robot.urdf"

EXPR_PATTERN = re.compile(r"\$\{([^}]+)\}")


def eval_expr(text: str, env: dict[str, object]) -> str:
    """Evaluate ${...} xacro math/variable expressions safely."""

    def repl(match: re.Match[str]) -> str:
        expr = match.group(1).strip()
        val = eval(expr, {"__builtins__": {}}, env)
        if isinstance(val, float):
            return f"{val:.8g}"
        return str(val)

    return EXPR_PATTERN.sub(repl, text)


def substitute_tree(elem: ET.Element, env: dict[str, object]) -> ET.Element:
    """Recursively substitute ${...} expressions and package:// paths in an XML element."""
    new_elem = ET.Element(elem.tag)
    for k, v in elem.attrib.items():
        resolved = eval_expr(v, env)
        if resolved.startswith("package://saps_bringup/"):
            rel = resolved.removeprefix("package://saps_bringup/")
            mesh_path = (BRINGUP_DIR / rel).resolve()
            if not mesh_path.is_file():
                raise FileNotFoundError(f"Missing STL mesh: {mesh_path}")
            # Use relative path from OUT_URDF_PATH directory so both VS Code URDF Loader and Isaac Sim work
            resolved = os.path.relpath(mesh_path, OUT_URDF_PATH.parent)
        new_elem.attrib[k] = resolved

    if elem.text:
        new_elem.text = eval_expr(elem.text, env)
    if elem.tail:
        new_elem.tail = elem.tail

    for child in elem:
        new_elem.append(substitute_tree(child, env))
    return new_elem


def add_minimal_inertial_if_needed(link_elem: ET.Element) -> None:
    """Ensure sensor/frame links without collision geometry have a valid minimal inertial block."""
    has_inertial = link_elem.find("inertial") is not None
    has_collision = link_elem.find("collision") is not None
    if not has_inertial and not has_collision:
        inertial = ET.SubElement(link_elem, "inertial")
        ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(inertial, "mass", {"value": "0.001"})
        ET.SubElement(
            inertial,
            "inertia",
            {
                "ixx": "1e-7",
                "ixy": "0.0",
                "ixz": "0.0",
                "iyy": "1e-7",
                "iyz": "0.0",
                "izz": "1e-7",
            },
        )


def append_silicone_pads(urdf_root: ET.Element) -> None:
    """Attach 3mm molded silicone fingertip pads (visual + analytical box collider) to both jaws."""
    mat = ET.SubElement(urdf_root, "material", {"name": "silicone_pad"})
    ET.SubElement(mat, "color", {"rgba": "0.72 0.90 0.92 0.90"})

    pad_specs = [
        ("gripper_left_pad_link", "gripper_left_pad_joint", "gripper_left_frame", "-0.0005 0.001 0.045"),
        ("gripper_right_pad_link", "gripper_right_pad_joint", "gripper_right_finger_link", "0.0005 0.001 0.045"),
    ]
    for link_name, joint_name, parent_name, origin_xyz in pad_specs:
        link_el = ET.SubElement(urdf_root, "link", {"name": link_name})

        vis = ET.SubElement(link_el, "visual")
        ET.SubElement(vis, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        vis_geom = ET.SubElement(vis, "geometry")
        ET.SubElement(vis_geom, "box", {"size": "0.003 0.026 0.038"})
        ET.SubElement(vis, "material", {"name": "silicone_pad"})

        col = ET.SubElement(link_el, "collision")
        ET.SubElement(col, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        col_geom = ET.SubElement(col, "geometry")
        ET.SubElement(col_geom, "box", {"size": "0.003 0.026 0.038"})

        inertial = ET.SubElement(link_el, "inertial")
        ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(inertial, "mass", {"value": "0.0035"})
        ET.SubElement(
            inertial,
            "inertia",
            {"ixx": "5e-7", "ixy": "0.0", "ixz": "0.0", "iyy": "4e-7", "iyz": "0.0", "izz": "2e-7"},
        )

        joint_el = ET.SubElement(urdf_root, "joint", {"name": joint_name, "type": "fixed"})
        ET.SubElement(joint_el, "parent", {"link": parent_name})
        ET.SubElement(joint_el, "child", {"link": link_name})
        ET.SubElement(joint_el, "origin", {"xyz": origin_xyz, "rpy": "0 0 0"})


def replace_rover_hollow_basket_collisions(urdf_root: ET.Element) -> None:
    """Replace base_link's solid bounding box with exact hollow rear basket colliders (1 deck + 4 walls)."""
    for link_el in urdf_root.findall("link"):
        if link_el.attrib.get("name") != "base_link":
            continue
        for old_col in list(link_el.findall("collision")):
            link_el.remove(old_col)

        # Exact CAD dimensions measured from rover_body.stl (in base_link frame):
        # - Lower chassis + basket floor: X [-0.165, +0.165], Y [-0.130, +0.130], Z [0.000, +0.080]
        # - Open-top rear basket cavity : X [-0.157, -0.020] (137mm), Y [-0.122, +0.122] (244mm), Z [0.080, 0.130] (50mm)
        box_specs = [
            ("rover_chassis_floor", "0.0 0.0 0.040", "0.330 0.260 0.080"),
            ("basket_rear_wall", "-0.161 0.0 0.105", "0.008 0.260 0.050"),
            ("basket_front_wall", "-0.0175 0.0 0.105", "0.005 0.260 0.050"),
            ("basket_left_wall", "-0.090 0.126 0.105", "0.150 0.008 0.050"),
            ("basket_right_wall", "-0.090 -0.126 0.105", "0.150 0.008 0.050"),
        ]
        for col_name, xyz, size in box_specs:
            col = ET.SubElement(link_el, "collision", {"name": col_name})
            ET.SubElement(col, "origin", {"xyz": xyz, "rpy": "0 0 0"})
            geom = ET.SubElement(col, "geometry")
            ET.SubElement(geom, "box", {"size": size})
        break


def build_urdf() -> Path:
    tree = ET.parse(XACRO_PATH)
    root = tree.getroot()

    env: dict[str, object] = {"pi": math.pi}
    macros: dict[str, tuple[list[str], list[ET.Element]]] = {}

    urdf_root = ET.Element("robot", {"name": root.attrib.get("name", "saps_robot")})

    prop_tag = f"{{{XACRO_NS}}}property"
    arg_tag = f"{{{XACRO_NS}}}arg"
    macro_tag = f"{{{XACRO_NS}}}macro"

    for child in root:
        if child.tag == arg_tag:
            continue
        if child.tag == prop_tag:
            name = child.attrib["name"]
            raw_val = child.attrib["value"]
            try:
                env[name] = float(eval_expr(raw_val, env))
            except ValueError:
                env[name] = eval_expr(raw_val, env)
            continue
        if child.tag == macro_tag:
            m_name = child.attrib["name"]
            m_params = child.attrib.get("params", "").split()
            macros[m_name] = (m_params, list(child))
            continue
        if child.tag == "ros2_control":
            # ros2_control hardware plugin tags are only for ROS 2 controller_manager, not Isaac Sim.
            continue

        if child.tag.startswith(f"{{{XACRO_NS}}}"):
            m_name = child.tag.removeprefix(f"{{{XACRO_NS}}}")
            if m_name not in macros:
                raise KeyError(f"Unknown xacro macro: {m_name}")
            m_params, body_elems = macros[m_name]
            local_env = dict(env)
            for p in m_params:
                raw_arg = eval_expr(child.attrib[p], env)
                try:
                    local_env[p] = float(raw_arg)
                except ValueError:
                    local_env[p] = raw_arg
            for body_el in body_elems:
                expanded = substitute_tree(copy.deepcopy(body_el), local_env)
                if expanded.tag == "link":
                    add_minimal_inertial_if_needed(expanded)
                urdf_root.append(expanded)
        else:
            expanded = substitute_tree(copy.deepcopy(child), env)
            if expanded.tag == "link":
                add_minimal_inertial_if_needed(expanded)
            urdf_root.append(expanded)

    replace_rover_hollow_basket_collisions(urdf_root)
    append_silicone_pads(urdf_root)
    # Enforce real hardware [-90 deg, +90 deg] cable-protection limit on wrist yaw (joint6)
    # and match gripper_left_joint upper limit (+1.05 rad) to its 5 mimic follower joints
    for j_el in urdf_root.findall("joint"):
        j_name = j_el.attrib.get("name")
        lim = j_el.find("limit")
        if lim is None:
            continue
        if j_name == "joint6":
            lim.attrib["lower"] = f"{-math.pi / 2.0:.7f}"
            lim.attrib["upper"] = f"{math.pi / 2.0:.7f}"
        elif j_name == "gripper_left_joint":
            lim.attrib["upper"] = "1.05"
    ET.indent(urdf_root, space="  ")
    OUT_URDF_PATH.parent.mkdir(parents=True, exist_ok=True)
    urdf_tree = ET.ElementTree(urdf_root)
    urdf_tree.write(OUT_URDF_PATH, encoding="utf-8", xml_declaration=True)
    return OUT_URDF_PATH


if __name__ == "__main__":
    out = build_urdf()
    verify_tree = ET.parse(out)
    r = verify_tree.getroot()
    links = [el.attrib["name"] for el in r.findall("link")]
    joints = [(el.attrib["name"], el.attrib["type"]) for el in r.findall("joint")]
    mimics = [el.attrib["name"] for el in r.findall("joint") if el.find("mimic") is not None]
    print(f"Generated URDF: {out}")
    print(f"Total links : {len(links)} -> {links}")
    print(f"Total joints: {len(joints)} (mimic joints: {len(mimics)} -> {mimics})")
