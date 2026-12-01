#!/usr/bin/env python3
"""从 arm_model 的固定基座模型生成「运动学基座（mocap）」MuJoCo 场景。

为什么需要单独一份模型：
  robotic_arm.xml 同时被现有 5 个 scene*.xml 使用，那些场景里的基座必须钉死在 world。

为什么用 mocap 而不是 freejoint：
  freejoint 的基座有质量，手臂反力会让它产生加速度；每步把 qpos/qvel 「钉回去」并不能
  消除这项加速度，手臂会看到一个被放大甚至反向的重力（离线实测初始 joint qacc 与固定
  基座相差 4 倍以上，控制器开重力前馈后会发散）。
  mocap 体没有自由度、没有加速度，手臂的关节动力学与固定基座模型逐位一致（离线对比：
  初始 joint qacc 完全相同），正好与控制器里的固定基座 Pinocchio 模型对齐。
  代价是基座速度不进入 MuJoCo 的科氏/离心项——本实验的基座速度下这项 < 0.3% g。

生成内容（输出到 --out-dir）：
  robotic_arm_mocap.xml   = robotic_arm.xml + base_link 的 mocap="true" + 基座抬高 base_z
  scene_base_motion.xml   = scene.xml，include 指向 robotic_arm_mocap.xml
  *.STL                   = 指向 --arm-model-dir 的符号链接（保持相对 mesh 路径不变）

  加 --elastic 时额外做「执行器级串联弹性」改写，产物改为：
  robotic_arm_elastic.xml / scene_base_ff.xml
  改写规则（只动指定的关节，其余关节保持原样）：
      parent ──> body link_i (原 joint_i)            // 原结构
  变成：
      parent ──> body {body}_motor (原 joint_i)      // 电机侧：力矩仍从这里进
                   └─> body link_i (joint_i_elastic) // 连杆侧：扭转弹簧 + 阻尼
  电机侧 body 继承原 body 的 pos/euler，连杆侧 body 归零，因此 elastic 关节角为 0 时
  运动学与源模型逐位一致；joint_i 这个名字留给电机侧，ros2_control 的 joint 名映射
  不需要改（状态接口读电机侧角度，effort 命令写电机侧力矩）。

用法：
  python3 generate_float_mjcf.py \
      --arm-model-dir $(ros2 pkg prefix arm_model)/share/arm_model/model \
      --out-dir /tmp/arm_base_motion
  python3 generate_float_mjcf.py \
      --arm-model-dir $(ros2 pkg prefix arm_model)/share/arm_model/model \
      --out-dir /tmp/arm_base_motion --elastic \
      --elastic-joints joint2,joint3,joint4 \
      --elastic-stiffness 1260,790,20 \
      --elastic-damping 7.5,4.7,0.12 \
      --elastic-armature 0.10,0.063,0.0016
"""

import argparse
import os
import re
import sys
import xml.etree.ElementTree as ET

BASE_BODY_RE = re.compile(r'<body\s+name="base_link"([^>]*)>')
INCLUDE_RE = re.compile(r'<include\s+file="robotic_arm\.xml"\s*/>')
GEOM_BASE_RE = re.compile(r'(<geom\b[^>]*mesh="base_link"[^>]*)/>')
ASSET_SUFFIXES = (".stl", ".obj", ".msh", ".png", ".jpg")


def fail(message):
    print("generate_float_mjcf: " + message, file=sys.stderr)
    sys.exit(1)


def parse_csv(value, cast, name):
    if value is None or value.strip() == "":
        return []
    try:
        return [cast(item.strip()) for item in value.split(",")]
    except ValueError as error:
        fail("cannot parse --%s '%s': %s" % (name, value, error))


def mocap_base_text(arm_text, base_z):
    """把 base_link 改成 mocap 体，并把它的网格移出碰撞。返回文本。"""
    if 'mocap="true"' in arm_text:
        fail("robotic_arm.xml already contains a mocap body; refusing to mark base_link again")

    match = BASE_BODY_RE.search(arm_text)
    if match is None:
        fail("cannot find '<body name=\"base_link\">'")
    attrs = match.group(1)
    if "pos=" in attrs:
        fail("base_link already has a 'pos' attribute; review the model before generating a mocap variant")

    open_tag = '<body name="base_link" pos="0 0 %.4f" mocap="true">' % base_z
    text = arm_text[: match.start()] + open_tag + arm_text[match.end():]

    geom_match = GEOM_BASE_RE.search(text)
    if geom_match is not None and "contype=" not in geom_match.group(0):
        replacement = geom_match.group(1) + ' contype="0" conaffinity="0"/>'
        text = text[: geom_match.start()] + replacement + text[geom_match.end():]
    return text


def find_body_parents(root):
    parents = {}
    for parent in root.iter():
        for child in list(parent):
            parents[child] = parent
    return parents


def find_body_with_joint(root, joint_name):
    for body in root.iter("body"):
        for child in list(body):
            if child.tag == "joint" and child.get("name") == joint_name:
                return body, child
    return None, None


def add_series_elasticity(arm_text, joints, stiffness, damping, armature, deflection_range):
    """把指定关节改成执行器级串联弹性，返回改写后的 XML 文本。

    电机侧 body 继承原 body 的位姿并保留 joint_i 名字；连杆侧 body 位姿归零，
    新增 joint_i_elastic（stiffness/damping/armature），原 inertial/geom/子 body
    全部留在连杆侧。
    """
    if len(joints) != len(stiffness) or len(joints) != len(damping) or len(joints) != len(armature):
        fail("elastic joints / stiffness / damping / armature 的长度必须一致")

    try:
        root = ET.fromstring(arm_text)
    except ET.ParseError as error:
        fail("cannot parse robotic_arm.xml as XML: %s" % error)

    for joint_name, k, d, jm in zip(joints, stiffness, damping, armature):
        if k <= 0.0 or d < 0.0 or jm <= 0.0:
            fail("elastic parameters must be positive for %s (K=%g, D=%g, armature=%g)"
                 % (joint_name, k, d, jm))

        parents = find_body_parents(root)
        body, joint = find_body_with_joint(root, joint_name)
        if body is None:
            fail("joint '%s' not found as a direct joint of a body" % joint_name)
        if body.get("name", "").endswith("_motor"):
            fail("body '%s' already looks like a motor-side body; refusing to nest again"
                 % body.get("name"))

        parent = parents.get(body)
        if parent is None:
            fail("body '%s' has no parent; cannot insert a motor-side body" % body.get("name"))

        joint_pos = joint.get("pos", "0 0 0")
        if joint_pos.strip() not in ("0 0 0", "0 0 0.0", "0.0 0.0 0.0"):
            fail("joint '%s' has non-zero pos '%s'; the elastic rewrite assumes the joint frame "
                 "is at the body origin" % (joint_name, joint_pos))
        axis = joint.get("axis")
        if not axis:
            fail("joint '%s' has no axis" % joint_name)

        # 原 body 的位姿搬到电机侧 body；连杆侧归零，保证 elastic 角为 0 时运动学不变。
        motor = ET.Element("body", {"name": body.get("name", joint_name) + "_motor"})
        for attr in ("pos", "euler", "quat", "axisangle", "xyaxes", "zaxis"):
            if attr in body.attrib:
                motor.set(attr, body.attrib.pop(attr))
        body.set("pos", "0 0 0")

        # 电机侧 body 必须是「有质量」的（MuJoCo 要求运动体质量/惯量 > mjMINVAL），
        # 但真正的转子惯量靠 joint 的 armature 表达；这里只放一个极小的占位惯量，
        # 避免它给整臂增加可观的质量。
        ET.SubElement(motor, "inertial", {
            "pos": "0 0 0",
            "mass": "0.001",
            "diaginertia": "1e-6 1e-6 1e-6",
        })

        # 原 joint 搬到电机侧，名字不变（ros2_control 的状态接口继续映射到它）。
        body.remove(joint)
        motor.append(joint)

        # 连杆侧新增扭转关节：同轴、同位置，弹簧参考角 0。
        elastic = ET.Element("joint", {
            "name": joint_name + "_elastic",
            "type": "hinge",
            "pos": joint_pos,
            "axis": axis,
            "stiffness": "%.9g" % k,
            "damping": "%.9g" % d,
            "armature": "%.9g" % jm,
            "range": "%.6g %.6g" % (-deflection_range, deflection_range),
            "limited": "true",
        })
        body.insert(0, elastic)

        # 用 motor 替换 parent 里的 body，再把 body 挂到 motor 下面。
        index = list(parent).index(body)
        parent.remove(body)
        parent.insert(index, motor)
        motor.append(body)

    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode")


def main():
    parser = argparse.ArgumentParser(description="Generate the mocap-base MuJoCo scene")
    parser.add_argument("--arm-model-dir", required=True, help="directory containing robotic_arm.xml / scene.xml")
    parser.add_argument("--out-dir", required=True, help="output directory (STL symlinks are created here)")
    parser.add_argument(
        "--base-z",
        type=float,
        default=0.06,
        help=(
            "lift the base by this many metres. 必须足够高：base_link/link1 的网格在基座原点"
            "以下约 34 mm，原始场景里它们本来就扎在地面里；基座一动，地面摩擦会直接拖住 joint1"
            "（实测关节滞后 57 mrad、末端误差 27 mm RMS）。0.06 留出约 26 mm 净空。"
        ),
    )
    parser.add_argument("--elastic", action="store_true", help="生成执行器级串联弹性场景")
    parser.add_argument("--elastic-joints", default="", help="逗号分隔的关节名，例如 joint2,joint3,joint4")
    parser.add_argument("--elastic-stiffness", default="", help="逗号分隔的扭转刚度 K [N·m/rad]")
    parser.add_argument("--elastic-damping", default="", help="逗号分隔的扭转阻尼 D [N·m·s/rad]")
    parser.add_argument("--elastic-armature", default="", help="逗号分隔的电机侧转子惯量 [kg·m²]")
    parser.add_argument(
        "--elastic-range",
        type=float,
        default=0.35,
        help="弹性关节的机械限位（弧度，双向）；只用于防止数值失控，不参与正常工况",
    )
    args = parser.parse_args()

    joints = [item for item in args.elastic_joints.split(",") if item.strip()]
    joints = [item.strip() for item in joints]
    stiffness = parse_csv(args.elastic_stiffness, float, "elastic-stiffness")
    damping = parse_csv(args.elastic_damping, float, "elastic-damping")
    armature = parse_csv(args.elastic_armature, float, "elastic-armature")

    if args.elastic and not joints:
        fail("--elastic requires --elastic-joints")

    model_dir = os.path.abspath(args.arm_model_dir)
    out_dir = os.path.abspath(args.out_dir)
    arm_path = os.path.join(model_dir, "robotic_arm.xml")
    scene_path = os.path.join(model_dir, "scene.xml")

    for path in (arm_path, scene_path):
        if not os.path.isfile(path):
            fail("missing input file: " + path)

    arm_text = open(arm_path, "r", encoding="utf-8").read()
    arm_mocap_text = mocap_base_text(arm_text, args.base_z)

    if args.elastic:
        arm_out_name = "robotic_arm_elastic.xml"
        scene_out_name = "scene_base_ff.xml"
        arm_out_text = add_series_elasticity(
            arm_mocap_text, joints, stiffness, damping, armature, args.elastic_range
        )
    else:
        arm_out_name = "robotic_arm_mocap.xml"
        scene_out_name = "scene_base_motion.xml"
        arm_out_text = arm_mocap_text

    scene_text = open(scene_path, "r", encoding="utf-8").read()
    scene_out_text, replaced = INCLUDE_RE.subn('<include file="%s"/>' % arm_out_name, scene_text)
    if replaced != 1:
        fail("expected exactly one '<include file=\"robotic_arm.xml\"/>' in " + scene_path)

    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, arm_out_name), "w", encoding="utf-8") as handle:
        handle.write(arm_out_text)
    with open(os.path.join(out_dir, scene_out_name), "w", encoding="utf-8") as handle:
        handle.write(scene_out_text)

    # MuJoCo 按 MJCF 文件所在目录解析 mesh 的相对路径，因此把资产软链到输出目录。
    for name in sorted(os.listdir(model_dir)):
        if not name.lower().endswith(ASSET_SUFFIXES):
            continue
        target = os.path.join(out_dir, name)
        source = os.path.join(model_dir, name)
        if os.path.islink(target) or os.path.isfile(target):
            os.remove(target)
        os.symlink(source, target)

    print(os.path.join(out_dir, scene_out_name))


if __name__ == "__main__":
    main()
