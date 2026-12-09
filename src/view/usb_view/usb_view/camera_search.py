"""搜索双目相机在交接区外侧的最佳固定安装点。

在多个随机布局下遍历候选安装点, 用 MuJoCo 分割渲染统计每个物块的可见像素,
按平均可见物块数与总可见像素选最佳, 结果写入 camera_config.json。
"""

import json
import numpy as np
import mujoco

from usb_view import geometry
from usb_view import scene
from usb_view.config import CAMERA_CONFIG_PATH
from usb_view.constants import SETTLE_STEPS

SEEDS = list(range(20))
CAM_Z = 0.175
BASELINE = 0.06
FOVY_DEG = 90.0
SEARCH_W, SEARCH_H = 400, 231
VIS_PIXEL_MIN = 150
CONFIG_PATH = CAMERA_CONFIG_PATH


def look_at_quat(pos, target):
    return geometry.matrix_to_quat_wxyz(geometry.look_at_rotation(pos, target))


def candidates():
    result = []
    for d in (0.05, 0.10, 0.20):
        result.append((f"x+{d:.2f}", (0.5 + d, 0.0, CAM_Z)))
        result.append((f"x-{d:.2f}", (-0.5 - d, 0.0, CAM_Z)))
        result.append((f"y+{d:.2f}", (0.0, 0.5 + d, CAM_Z)))
        result.append((f"y-{d:.2f}", (0.0, -0.5 - d, CAM_Z)))
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        off = 0.1 * 0.70710678
        result.append((f"c{sx}{sy}", (sx * (0.5 + off), sy * (0.5 + off), CAM_Z)))
    return result


def build_scene_xml(seed):
    rng = np.random.default_rng(seed)
    xml = scene.build_xml(rng)
    xml = xml.replace(
        'offwidth="800" offheight="600"',
        f'offwidth="{SEARCH_W}" offheight="{SEARCH_H}"',
    )
    probe = (
        f'<camera name="probe" pos="0 0 {CAM_Z}" xyaxes="1 0 0 0 1 0" '
        f'fovy="{FOVY_DEG}"/>'
    )
    return xml.replace("</worldbody>", probe + "\n  </worldbody>")


def geom_to_body_names(model):
    mapping = {}
    for g in range(model.ngeom):
        body_id = int(model.geom_bodyid[g])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        if name and (name.startswith("big_") or name.startswith("sky_")):
            mapping[g] = name
    return mapping


def evaluate_scene(seed, cands, accum):
    model = mujoco.MjModel.from_xml_string(build_scene_xml(seed))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=SETTLE_STEPS)
    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "probe")
    geom_map = geom_to_body_names(model)
    geom_enum = int(mujoco.mjtObj.mjOBJ_GEOM)

    renderer = mujoco.Renderer(model, height=SEARCH_H, width=SEARCH_W)
    renderer.enable_segmentation_rendering()
    for name, pos in cands:
        quat = look_at_quat(pos, (0.0, 0.0, 0.20))
        model.cam_pos[cam_id] = pos
        model.cam_pos0[cam_id] = pos
        model.cam_quat[cam_id] = quat
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera="probe")
        seg = renderer.render()
        objid, objtype = seg[:, :, 0], seg[:, :, 1]
        per_body = {}
        for gid, body_name in geom_map.items():
            count = int(np.sum((objid == gid) & (objtype == geom_enum)))
            per_body[body_name] = per_body.get(body_name, 0) + count
        visible = [b for b, c in per_body.items() if c >= VIS_PIXEL_MIN]
        accum[name]["visible_counts"].append(len(visible))
        accum[name]["pixels"].append(sum(per_body[b] for b in visible))
    renderer.close()


def main():
    cands = candidates()
    accum = {name: {"visible_counts": [], "pixels": []} for name, _ in cands}
    for seed in SEEDS:
        evaluate_scene(seed, cands, accum)
        print(f"seed {seed} done", flush=True)

    ranked = []
    for name, values in accum.items():
        mean_visible = float(np.mean(values["visible_counts"]))
        mean_pixels = float(np.mean(values["pixels"]))
        ranked.append((mean_visible, mean_pixels, name))
    ranked.sort(reverse=True)

    print("\nranking (mean_visible, mean_pixels, candidate):")
    for item in ranked[:8]:
        print(f"  {item[0]:.2f}  {item[1]:.0f}  {item[2]}")

    best_name = ranked[0][2]
    best_pos = dict(cands)[best_name]
    config = {
        "name": best_name,
        "position": [float(v) for v in best_pos],
        "target": [0.0, 0.0, 0.20],
        "quaternion_wxyz": [float(v) for v in look_at_quat(best_pos, (0, 0, 0.20))],
        "baseline": BASELINE,
        "camera_height": CAM_Z,
        "fovy_deg": FOVY_DEG,
        "image_width": 800,
        "image_height": 462,
        "search": {
            "seeds": SEEDS,
            "mean_visible_blocks": ranked[0][0],
            "mean_visible_pixels": ranked[0][1],
        },
    }
    with open(CONFIG_PATH, "w", encoding="utf-8") as f:
        json.dump(config, f, ensure_ascii=False, indent=2)
    print(f"\nwrote {CONFIG_PATH}: {best_name} {best_pos}")


if __name__ == "__main__":
    main()