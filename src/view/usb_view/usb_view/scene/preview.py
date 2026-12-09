"""场景预览渲染与命令行入口。"""

import argparse

import mujoco
import numpy as np
from PIL import Image

from usb_view.config import OUTPUTS_DIR, SCENES_DIR, load_camera_config
from usb_view.constants import SETTLE_STEPS
from usb_view.scene.layout import DEFAULT_SEED
from usb_view.scene.xml import (
    HEIGHT,
    TEXTURE_DIR,
    WIDTH,
    build_xml,
    create_noise_textures,
    save_xml,
)

SEED = DEFAULT_SEED
OUT_XML = SCENES_DIR / "scene.xml"
OUT_TEXTURED_XML = SCENES_DIR / "scene_textured.xml"
OUT_PNG = OUTPUTS_DIR / "scene_render.png"


def render_preview(xml, out_png=OUT_PNG):
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=SETTLE_STEPS)
    renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)
    renderer.update_scene(data, camera="view")
    rgb = renderer.render()
    renderer.close()
    Image.fromarray(rgb).save(out_png)


def main():
    parser = argparse.ArgumentParser(description="生成 MuJoCo 交接区场景")
    parser.add_argument("--textured", action="store_true", help="生成纹理版 scene_textured.xml")
    parser.add_argument("--big-count", type=int, default=4, help="大地块数量")
    parser.add_argument("--sky-count", type=int, default=2, help="天空块数量")
    parser.add_argument("--max-big-layers", type=int, default=3, help="大块最大堆叠层数")
    parser.add_argument("--stack-offset", type=float, default=0.0, help="上层大块单轴水平偏移幅度(m)")
    parser.add_argument(
        "--stack-yaw-deg", type=float, default=0.0, help="上层大块相对下层的偏航幅度(deg)"
    )
    args = parser.parse_args()

    rng = np.random.default_rng(SEED)
    yaw_jitter = float(np.deg2rad(args.stack_yaw_deg))
    if args.textured:
        create_noise_textures()
        config = load_camera_config()
        xml = build_xml(
            rng,
            textured=True,
            camera_config=config,
            big_count=args.big_count,
            sky_count=args.sky_count,
            max_big_layers=args.max_big_layers,
            stack_offset=args.stack_offset,
            stack_yaw_jitter=yaw_jitter,
        )
        save_xml(xml, OUT_TEXTURED_XML)
        print(f"wrote {OUT_TEXTURED_XML} and {TEXTURE_DIR}/")
    else:
        xml = build_xml(
            rng,
            big_count=args.big_count,
            sky_count=args.sky_count,
            max_big_layers=args.max_big_layers,
            stack_offset=args.stack_offset,
            stack_yaw_jitter=yaw_jitter,
        )
        save_xml(xml, OUT_XML)
        render_preview(xml)
        print(f"wrote {OUT_XML} and {OUT_PNG}")