"""项目路径与相机配置。"""

import json
import os
from pathlib import Path

# ament 安装后 Python 模块在 site-packages，而 config/scenes/assets 在 share/view/usb_view。
# launch 通过 USB_VIEW_ROOT 指向 share 目录；源码树直接运行时保持原行为。
_DEFAULT_ROOT = Path(__file__).resolve().parent.parent
PROJECT_ROOT = (Path(os.environ["USB_VIEW_ROOT"]).expanduser()
                if os.environ.get("USB_VIEW_ROOT") else _DEFAULT_ROOT)
CONFIG_DIR = PROJECT_ROOT / "config"
SCENES_DIR = PROJECT_ROOT / "scenes"
TEXTURES_DIR = PROJECT_ROOT / "assets" / "textures"
OUTPUTS_DIR = PROJECT_ROOT / "outputs"

CAMERA_CONFIG_PATH = CONFIG_DIR / "camera.json"
REAL_CAMERA_CONFIG_PATH = CONFIG_DIR / "camera_real.json"
SCENE_PATH = SCENES_DIR / "scene.xml"
TEXTURED_SCENE_PATH = SCENES_DIR / "scene_textured.xml"


def load_camera_config(path=None):
    target = Path(path) if path else CAMERA_CONFIG_PATH
    with open(target, "r", encoding="utf-8") as handle:
        return json.load(handle)