"""默认启动 MuJoCo 仿真 UI。

用法:
  python3 simulate.py             # 纯色场景 scene.xml
  python3 simulate.py --textured  # 纹理场景 scene_textured.xml
  python3 simulate.py --paused    # 启动时暂停

快捷键: R 重置场景, 空格/P 暂停或继续。
"""

import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer

from usb_view.config import SCENE_PATH, TEXTURED_SCENE_PATH
from usb_view.scene.xml import ensure_textured_scene

DEFAULT_SCENE = SCENE_PATH
TEXTURED_SCENE = TEXTURED_SCENE_PATH


def load_model(path):
    target = Path(path)
    if target == TEXTURED_SCENE_PATH:
        target = ensure_textured_scene(target)
    with open(target, "r", encoding="utf-8") as f:
        return mujoco.MjModel.from_xml_string(f.read())


def main():
    parser = argparse.ArgumentParser(description="启动 MuJoCo 交接区仿真 UI")
    parser.add_argument("--textured", action="store_true", help="使用纹理版场景")
    parser.add_argument("--scene", default=None, help="指定场景 XML 路径")
    parser.add_argument("--paused", action="store_true", help="启动时暂停仿真")
    args = parser.parse_args()

    scene_path = args.scene or (TEXTURED_SCENE if args.textured else DEFAULT_SCENE)
    model = load_model(scene_path)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    paused = [args.paused]

    def key_callback(keycode):
        if keycode == ord("R"):
            mujoco.mj_resetData(model, data)
            mujoco.mj_forward(model, data)
        elif keycode in (ord(" "), ord("P")):
            paused[0] = not paused[0]

    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        while viewer.is_running():
            step_start = time.time()
            if not paused[0]:
                mujoco.mj_step(model, data)
            viewer.sync()
            elapsed = time.time() - step_start
            if elapsed < model.opt.timestep:
                time.sleep(model.opt.timestep - elapsed)


if __name__ == "__main__":
    main()