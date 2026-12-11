"""按块心世界坐标排序检测结果，供 ROS 目标选择与检测 UI 编号共用。

规则（base_link 世界坐标：机械臂 base 在原点、面向 +x、+z 向上、+y 为左侧）：

- 先按 ``zone_center.x`` 分近/远两组：近组整体排在远组前；远组保留，不删除，
  近组某类别为空时才回退到远组。``zone_center=None`` 时不分组。
- 组内先按 z 降序：与当前最高块高差 ≤5cm 的视为同一排。
- 同一排内按 y 降序（+y 为左）：与最左块左右差 ≤5cm 的视为同一列。
- 同一排同一列内按 x 升序：离机械臂 base 近的优先。
- 不再使用相机距离或可见像素；结果只由块心世界坐标决定。
"""

from __future__ import annotations

import numpy as np

ORDER_Z_TOLERANCE_M = 0.05
ORDER_Y_TOLERANCE_M = 0.05


def _position(item) -> np.ndarray:
    return np.asarray(item.position, dtype=float).reshape(3)


def _order_group(group):
    """同一近/远组内：z 排 → y 列 → x 升序。"""
    remaining = list(group)
    ordered = []
    while remaining:
        top_z = max(float(_position(item)[2]) for item in remaining)
        row = [
            item for item in remaining
            if float(_position(item)[2]) >= top_z - ORDER_Z_TOLERANCE_M
        ]
        leftmost_y = max(float(_position(item)[1]) for item in row)
        column = [
            item for item in row
            if float(_position(item)[1]) >= leftmost_y - ORDER_Y_TOLERANCE_M
        ]
        column.sort(key=lambda item: float(_position(item)[0]))
        ordered.extend(column)
        chosen = {id(item) for item in column}
        remaining = [item for item in remaining if id(item) not in chosen]
    return ordered


def order_by_priority(detections, category: str, zone_center=None):
    """返回某一类检测的完整优先级顺序（可重复调用 select_by_order 得到同一序列）。"""
    kind = str(category).strip().lower()
    if kind not in ('big', 'sky'):
        raise ValueError('category 只支持 big / sky（收到 %r）' % category)
    pool = [
        item for item in detections
        if str(item.category).strip().lower() == kind
    ]
    if zone_center is None:
        return _order_group(pool)
    zone_x = float(np.asarray(zone_center, dtype=float).reshape(-1)[0])
    near = [item for item in pool if float(_position(item)[0]) < zone_x]
    far = [item for item in pool if float(_position(item)[0]) >= zone_x]
    return _order_group(near) + _order_group(far)


def select_by_order(detections, category: str, zone_center=None):
    """返回某一类里优先级最高的检测；没有该类检测时返回 None。"""
    ordered = order_by_priority(detections, category, zone_center)
    return ordered[0] if ordered else None


def assign_labels(detections, zone_center=None):
    """按类别给检测对象写入 `label`（big_0 / big_1 / sky_0 ...）。"""
    for category in ('big', 'sky'):
        for index, item in enumerate(
                order_by_priority(detections, category, zone_center)):
            item.label = '%s_%d' % (category, index)
    return detections
