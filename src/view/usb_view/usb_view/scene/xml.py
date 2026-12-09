"""场景 XML 构建、纹理生成与落盘。"""

import os
from pathlib import Path

import numpy as np
from PIL import Image

from usb_view import geometry
from usb_view.config import TEXTURES_DIR, TEXTURED_SCENE_PATH, load_camera_config
from usb_view.constants import BIG_HALF, SKY_HALF, SKY_HALF_Z
from usb_view.scene.layout import DEFAULT_SEED, HANDOVER_HALF, place_blocks, z_quat

GROUND_PLANE_Z = -0.002
WIDTH, HEIGHT = 800, 600
CAM_POS = np.array([1.15, -1.15, 0.95])
CAM_TARGET = np.array([0.0, 0.0, 0.05])
TEXTURE_DIR = TEXTURES_DIR


def block_xml(e, x, y, z, ang, red_top):

    name = f"{e['kind']}_{e['idx']}"
    q = z_quat(ang)
    quat = f"{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}"
    head = (
        f'    <body name="{name}" pos="{x:.6f} {y:.6f} {z:.6f}"'
        f' quat="{quat}">\n      <freejoint/>\n'
    )
    if e["kind"] == "big":
        half = e["half"]
        geom = (
            f'      <geom type="box" size="{half} {half} {half}"'
            f' material="red" mass="{e["mass"]}" friction="1.5 0.005 0.0001"/>\n'
        )
    else:
        top_mat, bot_mat = ("red", "blue") if red_top else ("blue", "red")
        geom = (
            f'      <geom type="box" size="{SKY_HALF} {SKY_HALF} {SKY_HALF_Z}"'
            f' pos="0 0 {SKY_HALF_Z}" material="{top_mat}" mass="{e["mass"] / 2.0}"'
            f' friction="1.5 0.005 0.0001"/>\n'
            f'      <geom type="box" size="{SKY_HALF} {SKY_HALF} {SKY_HALF_Z}"'
            f' pos="0 0 {-SKY_HALF_Z}" material="{bot_mat}" mass="{e["mass"] / 2.0}"'
            f' friction="1.5 0.005 0.0001"/>\n'
        )
    return head + geom + "    </body>"


def create_noise_textures(out_dir=TEXTURE_DIR):
    """生成轻微程序化噪声纹理, 保留红/蓝主色, 为双目匹配提供纹理细节。"""
    os.makedirs(out_dir, exist_ok=True)
    specs = {"red_noise.png": ((0.85, 0.10, 0.10), 1001), "blue_noise.png": ((0.10, 0.30, 0.85), 1002)}
    for filename, (base, seed) in specs.items():
        rng = np.random.default_rng(seed)
        size = 256
        img = np.ones((size, size, 3), dtype=np.float64) * np.array(base)
        img += rng.normal(0.0, 0.10, (size, size, 1))
        for _ in range(160):
            cx, cy = rng.integers(0, size, 2)
            radius = int(rng.integers(2, 9))
            delta = rng.uniform(-0.18, 0.18, 3)
            y0, y1 = max(0, cy - radius), min(size, cy + radius)
            x0, x1 = max(0, cx - radius), min(size, cx + radius)
            yy, xx = np.ogrid[y0:y1, x0:x1]
            mask = (xx - cx) ** 2 + (yy - cy) ** 2 <= radius * radius
            img[y0:y1, x0:x1][mask] += delta
        img = np.clip(img, 0.0, 1.0)
        Image.fromarray((img * 255).astype(np.uint8)).save(os.path.join(out_dir, filename))


def material_assets(textured):
    if not textured:
        return """
    <material name="red" rgba="0.85 0.1 0.1 1" specular="0.2" shininess="0.3"/>
    <material name="blue" rgba="0.1 0.3 0.85 1" specular="0.2" shininess="0.3"/>"""
    return f"""
    <texture name="red_tex" type="2d" file="{TEXTURES_DIR / 'red_noise.png'}"/>
    <texture name="blue_tex" type="2d" file="{TEXTURES_DIR / 'blue_noise.png'}"/>
    <material name="red" texture="red_tex" specular="0.2" shininess="0.3"/>
    <material name="blue" texture="blue_tex" specular="0.2" shininess="0.3"/>"""


def stereo_camera_xml(config):
    base = np.array(config["position"], dtype=float)
    rotation = geometry.quat_wxyz_to_matrix(config["quaternion_wxyz"])
    x_axis, y_axis = rotation[:, 0], rotation[:, 1]
    half_baseline = float(config["baseline"]) / 2.0
    fovy = float(config["fovy_deg"])
    xyaxes = " ".join(f"{v:.6f}" for v in np.concatenate([x_axis, y_axis]))
    lines = []
    for name, sign in (("cam_left", -1.0), ("cam_right", 1.0)):
        pos = base + sign * half_baseline * x_axis
        pos_str = " ".join(f"{v:.6f}" for v in pos)
        lines.append(
            f'    <camera name="{name}" pos="{pos_str}" xyaxes="{xyaxes}" fovy="{fovy}"/>'
        )
    return "\n".join(lines)


def build_xml(
    rng,
    textured=False,
    camera_config=None,
    big_count=4,
    sky_count=2,
    max_big_layers=3,
    stack_offset=0.0,
    stack_yaw_jitter=0.0,
):
    parts = []
    blocks = place_blocks(
        rng,
        big_count=big_count,
        sky_count=sky_count,
        max_big_layers=max_big_layers,
        stack_offset=stack_offset,
        stack_yaw_jitter=stack_yaw_jitter,
    )
    for e, x, y, z, ang, red_top in blocks:
        parts.append(block_xml(e, x, y, z, ang, e.get("red_top", red_top)))
    blocks = "\n".join(parts)

    if camera_config:
        width = int(camera_config["image_width"])
        height = int(camera_config["image_height"])
        cameras = stereo_camera_xml(camera_config) + "\n"
    else:
        width, height = WIDTH, HEIGHT
        rotation = geometry.look_at_rotation(CAM_POS, CAM_TARGET)
        xyaxes = np.concatenate([rotation[:, 0], rotation[:, 1]])
        xyaxes_str = " ".join(f"{v:.6f}" for v in xyaxes)
        cam_pos_str = " ".join(f"{v:.6f}" for v in CAM_POS)
        cameras = f'    <camera name="view" pos="{cam_pos_str}" xyaxes="{xyaxes_str}"/>\n'

    return f"""<mujoco model="handover_scene">
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>
  <visual>
    <global offwidth="{width}" offheight="{height}" azimuth="120" elevation="-20"/>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.35 0.35 0.35" specular="0.1 0.1 0.1"/>
  </visual>
  <asset>
    <material name="ground_gray" rgba="0.45 0.45 0.48 1" specular="0.05" shininess="0.1"/>
    <material name="handover_yellow" rgba="0.95 0.8 0.05 1" specular="0.15" shininess="0.2"/>{material_assets(textured)}
  </asset>
  <worldbody>
    <light pos="1.5 -1.5 2.5" dir="-0.4 0.4 -1" diffuse="0.9 0.9 0.9" ambient="0.2 0.2 0.2"/>
    <geom name="ground" type="plane" pos="0 0 {GROUND_PLANE_Z}" size="2 2 0.1" material="ground_gray" friction="1.5 0.005 0.0001"/>
    <geom name="handover" type="box" pos="0 0 -0.001" size="{HANDOVER_HALF} {HANDOVER_HALF} 0.001" material="handover_yellow" friction="1.5 0.005 0.0001"/>
{blocks}
{cameras}  </worldbody>
</mujoco>
"""


def save_xml(xml, out_path):
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(xml)
    return out_path


def ensure_textured_scene(path=None):
    """确保纹理场景文件存在, 缺失时按默认布局自动生成。"""
    target = Path(path) if path else TEXTURED_SCENE_PATH
    if target.exists():
        return target
    create_noise_textures()
    config = load_camera_config()
    xml = build_xml(
        np.random.default_rng(DEFAULT_SEED), textured=True, camera_config=config
    )
    target.parent.mkdir(parents=True, exist_ok=True)
    save_xml(xml, target)
    return target