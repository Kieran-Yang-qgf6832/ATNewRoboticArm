"""识别结果导出、场景加载与真值读取。"""

import json
from pathlib import Path

import cv2
import mujoco
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from usb_view.config import OUTPUTS_DIR, TEXTURED_SCENE_PATH, load_camera_config
from usb_view.constants import SETTLE_STEPS
from usb_view.scene.xml import ensure_textured_scene
from usb_view.vision.pipeline import recognize
from usb_view.vision.stereo import StereoRig

SCENE_PATH = TEXTURED_SCENE_PATH
RESULT_JSON = OUTPUTS_DIR / "vision_result.json"
ANNOTATED_PNG = OUTPUTS_DIR / "vision_annotated.png"


def save_outputs(results, left_rgb, out_json=RESULT_JSON, out_png=ANNOTATED_PNG):
    annotated = left_rgb.copy()
    payload = []
    for det in results:
        x, y, w, h = cv2.boundingRect(det.mask)
        color = (0, 255, 0) if det.category == "big" else (255, 255, 0)
        cv2.rectangle(annotated, (x, y), (x + w, y + h), color, 2)
        label = f"{det.category} ({det.position[0]:.2f},{det.position[1]:.2f},{det.position[2]:.2f})"
        cv2.putText(annotated, label, (x, max(12, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
        payload.append(
            {
                "category": det.category,
                "position": [round(float(v), 4) for v in det.position],
                "quaternion_wxyz": [round(float(v), 4) for v in det.quaternion],
                "size": det.size,
                "visible_pixels": int(det.mask.sum()),
            }
        )
    Image.fromarray(annotated).save(out_png)
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)
    return payload


def load_scene(path=SCENE_PATH):
    target = Path(path)
    if not target.exists():
        target = ensure_textured_scene(target)
    with open(target, "r", encoding="utf-8") as handle:
        model = mujoco.MjModel.from_xml_string(handle.read())
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=SETTLE_STEPS)
    return model, data


def truth_states(model, data):
    states = {}
    for i in range(model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i)
        if name and (name.startswith("big_") or name.startswith("sky_")):
            rotation = data.xmat[i].reshape(3, 3).copy()
            if name.startswith("sky_"):
                red_top = True
                for g in range(model.ngeom):
                    if int(model.geom_bodyid[g]) != i or float(model.geom_pos[g][2]) <= 0:
                        continue
                    material = mujoco.mj_id2name(
                        model, mujoco.mjtObj.mjOBJ_MATERIAL, int(model.geom_matid[g])
                    )
                    red_top = material == "red"
                    break
                if not red_top:
                    rotation = rotation @ Rotation.from_euler("x", np.pi).as_matrix()
            states[name] = {
                "category": "big" if name.startswith("big_") else "sky",
                "position": data.xpos[i].copy(),
                "rotation": rotation,
            }
    return states


def main():
    config = load_camera_config()
    rig = StereoRig(config)
    model, data = load_scene()
    results, left, _ = recognize(model, data, rig)
    payload = save_outputs(results, left)
    print("detected:")
    for item in payload:
        print(" ", item)
    print("\ntruth:")
    for name, state in truth_states(model, data).items():
        print(f"  {name}: cat={state['category']} pos={state['position'].round(3).tolist()}")