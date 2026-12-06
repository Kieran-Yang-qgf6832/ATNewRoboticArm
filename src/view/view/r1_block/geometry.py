import numpy as np


def xyz(vector):
    return np.array([vector.x, vector.y, vector.z])


def rotation(quaternion):
    x, y, z = xyz(quaternion)
    w = quaternion.w
    norm = x*x + y*y + z*z + w*w
    if not np.isfinite(norm) or abs(norm - 1.0) > 0.01:
        raise ValueError("TF 或目标的四元数无效")
    scale = 2.0 / norm
    return np.array([
        [1 - scale*(y*y + z*z), scale*(x*y - z*w), scale*(x*z + y*w)],
        [scale*(x*y + z*w), 1 - scale*(x*x + z*z), scale*(y*z - x*w)],
        [scale*(x*z - y*w), scale*(y*z + x*w), 1 - scale*(x*x + y*y)],
    ])
