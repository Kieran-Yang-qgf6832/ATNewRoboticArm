"""usb_stereo 双目配置构造测试（不依赖 ROS）。"""

import numpy as np

from usb_view.vision import StereoRig
from view.usb_stereo import rig


def _k():
    return np.array([[608.0, 0.0, 320.0],
                     [0.0, 608.0, 240.0],
                     [0.0, 0.0, 1.0]])


def test_sim_config_roundtrip():
    t_world_opt = np.eye(4)
    t_world_opt[:3, 3] = [0.7, 0.0, 0.175]
    config = rig.build_sim_config(
        _k(), _k(), (640, 480), t_world_opt, [0.76, 0.0, 0.175])
    stereo = StereoRig(config)
    assert abs(config['baseline'] - 0.06) < 1e-9
    assert np.allclose(stereo.left_position, [0.7, 0.0, 0.175])
    assert np.allclose(stereo.right_position, [0.76, 0.0, 0.175])
    assert stereo.f == 608.0


def test_sim_config_rejects_wrong_right_intrinsics():
    wrong = _k()
    wrong[0, 0] = 500.0
    try:
        rig.build_sim_config(
            _k(), wrong, (640, 480), np.eye(4), [0.06, 0.0, 0.0])
    except ValueError as exc:
        assert 'fx' in str(exc)
    else:
        raise AssertionError('左右目内参不一致应当报错')


def test_sim_config_rejects_vertical_baseline():
    try:
        rig.build_sim_config(
            _k(), _k(), (640, 480), np.eye(4), [0.0, 0.06, 0.0])
    except ValueError as exc:
        assert '右目不在左目' in str(exc)
    else:
        raise AssertionError('竖直基线不应被当作水平双目')
