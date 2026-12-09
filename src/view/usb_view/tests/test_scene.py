"""场景构建冒烟测试。"""

import mujoco
import numpy as np

from usb_view import scene


def test_scene_has_six_blocks():
    xml = scene.build_xml(np.random.default_rng(42))
    model = mujoco.MjModel.from_xml_string(xml)
    names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i)
        for i in range(model.nbody)
    ]
    blocks = [n for n in names if n and (n.startswith("big_") or n.startswith("sky_"))]
    assert len(blocks) == 6
    assert sum(n.startswith("big_") for n in blocks) == 4
    assert sum(n.startswith("sky_") for n in blocks) == 2


def test_layout_stable_for_seeds():
    for seed in range(5):
        xml = scene.build_xml(np.random.default_rng(seed))
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        mujoco.mj_step(model, data, nstep=3000)
        for i in range(model.nbody):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i)
            if name and (name.startswith("big_") or name.startswith("sky_")):
                position = data.xpos[i]
                assert abs(position[0]) < 0.55
                assert abs(position[1]) < 0.55
                assert position[2] > -0.05


def test_stack_offset_changes_layout():
    def big_positions(**kwargs):
        xml = scene.build_xml(np.random.default_rng(1), **kwargs)
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        return sorted(
            (
                data.xpos[i].copy()
                for i in range(model.nbody)
                if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i) or "").startswith("big_")
            ),
            key=lambda position: tuple(position),
        )

    aligned = big_positions()
    offset = big_positions(stack_offset=0.1, stack_yaw_jitter=np.deg2rad(15.0))
    assert not np.allclose(aligned, offset)


def test_arbitrary_counts():
    for big_count, sky_count in ((2, 1), (6, 3), (10, 5)):
        xml = scene.build_xml(
            np.random.default_rng(7),
            big_count=big_count,
            sky_count=sky_count,
            max_big_layers=5,
        )
        model = mujoco.MjModel.from_xml_string(xml)
        names = [
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i)
            for i in range(model.nbody)
        ]
        assert sum((n or "").startswith("big_") for n in names) == big_count
        assert sum((n or "").startswith("sky_") for n in names) == sky_count