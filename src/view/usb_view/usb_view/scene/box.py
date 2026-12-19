"""封口薄壁箱的 MJCF 几何生成。

外轮廓尺寸保持不变，8 mm 壁厚向内形成封闭空腔；同一 body 内的
多块 box geom 默认互不碰撞，正好用来拼装箱壁。质量按各板体积
比例分配到 geom 的 mass 属性，省略 body <inertial> 时由 MuJoCo
自动推导质心与惯性。
"""

from usb_view.constants import BOX_WALL


def box_panels(half, wall=BOX_WALL, split_ratio=None):
    """返回 [(后缀, size, pos, finish)]。

    half 支持标量（立方体）或 (hx, hy, hz)；finish 为 top/bottom，
    用于把侧壁上下分段的天空块映射到红蓝两色。split_ratio 为
    下半段占外轮廓高度的比例，None 表示整体单色。
    """
    if isinstance(half, (int, float)):
        hx = hy = hz = float(half)
    else:
        hx, hy, hz = (float(value) for value in half)
    t = float(wall)
    if not (0.0 < t < min(hx, hy, hz)):
        raise ValueError('wall must be smaller than half extents')

    panels = [
        ('bottom', (hx, hy, t / 2.0), (0.0, 0.0, -hz + t / 2.0), 'bottom'),
        ('top', (hx, hy, t / 2.0), (0.0, 0.0, hz - t / 2.0), 'top'),
    ]
    side_half_y = hy - t
    side_half_x = hx - t
    if split_ratio is None:
        panels.extend([
            ('front', (hx, t / 2.0, hz - t), (0.0, -hy + t / 2.0, 0.0), 'top'),
            ('back', (hx, t / 2.0, hz - t), (0.0, hy - t / 2.0, 0.0), 'top'),
            ('left', (t / 2.0, side_half_y, hz - t), (-hx + t / 2.0, 0.0, 0.0), 'top'),
            ('right', (t / 2.0, side_half_y, hz - t), (hx - t / 2.0, 0.0, 0.0), 'top'),
        ])
        return panels

    ratio = float(split_ratio)
    if not (0.0 < ratio < 1.0):
        raise ValueError('split_ratio must be in (0, 1)')
    split_z = -hz + ratio * 2.0 * hz
    lower_bottom = -hz + t
    upper_top = hz - t
    if split_z <= lower_bottom or split_z >= upper_top:
        raise ValueError('split_ratio leaves zero-height side panel')
    lower_half = (split_z - lower_bottom) / 2.0
    upper_half = (upper_top - split_z) / 2.0
    lower_center = (lower_bottom + split_z) / 2.0
    upper_center = (split_z + upper_top) / 2.0

    for suffix, x_pos, y_pos, size in (
            ('front', 0.0, -hy + t / 2.0, (hx, t / 2.0)),
            ('back', 0.0, hy - t / 2.0, (hx, t / 2.0)),
            ('left', -hx + t / 2.0, 0.0, (t / 2.0, side_half_y)),
            ('right', hx - t / 2.0, 0.0, (t / 2.0, side_half_y))):
        panels.append(('%s_lower' % suffix, (size[0], size[1], lower_half),
                       (x_pos, y_pos, lower_center), 'bottom'))
        panels.append(('%s_upper' % suffix, (size[0], size[1], upper_half),
                       (x_pos, y_pos, upper_center), 'top'))
    return panels


def _panel_volume(size):
    return 8.0 * size[0] * size[1] * size[2]


def _geom_line(name, size, pos, mass, group, material=None, rgba=None,
               friction=None, solref=None, contype=None, conaffinity=None,
               indent='      '):
    attrs = [
        'name="%s"' % name,
        'type="box"',
        'size="%.6f %.6f %.6f"' % size,
        'pos="%.6f %.6f %.6f"' % pos,
        'mass="%.6f"' % mass,
        'group="%d"' % group,
    ]
    if material:
        attrs.append('material="%s"' % material)
    elif rgba:
        attrs.append('rgba="%s"' % rgba)
    if friction:
        attrs.append('friction="%s"' % friction)
    if solref:
        attrs.append('solref="%s"' % solref)
    if contype is not None:
        attrs.append('contype="%d"' % contype)
    if conaffinity is not None:
        attrs.append('conaffinity="%d"' % conaffinity)
    return indent + '<geom ' + ' '.join(attrs) + '/>'


def geoms_xml(name, half, *, mass, wall=BOX_WALL, split_ratio=None,
              top_material=None, bottom_material=None,
              top_rgba=None, bottom_rgba=None,
              friction=None, solref=None, group=0,
              contype=None, conaffinity=None, visual_lower_grow=0.0,
              visual_split_axis='z', indent='      '):
    """生成封口箱的视觉代理与碰撞板件 XML 行。

    视觉用一个与旧实心块完全一致的单 box（天空块为两个半盒），
    保证双目纹理匹配与识别链路零回退；8 mm 薄壁板件以 rgba 全透明
    参与碰撞，承担真实空心箱的接触与动力学。

    visual_split_axis='z'（默认）：上下分色，top_material 在 +z 半盒；
    visual_split_axis='x'：左右分色，top_material 在 -x 半盒、
    bottom_material 在 +x 半盒。碰撞板件始终按原 split_ratio 生成。
    """
    if isinstance(half, (int, float)):
        hx = hy = hz = float(half)
    else:
        hx, hy, hz = (float(value) for value in half)

    lines = []
    if split_ratio is None:
        lines.append(_geom_line(
            '%s_visual' % name, (hx, hy, hz), (0.0, 0.0, 0.0), 0.0, group,
            material=top_material, rgba=top_rgba, contype=0, conaffinity=0,
            indent=indent))
    else:
        ratio = float(split_ratio)
        axis = str(visual_split_axis).lower()
        if axis not in ('z', 'x'):
            raise ValueError('visual_split_axis 只支持 z 或 x：%s' % axis)
        if axis == 'x':
            split = -hx + ratio * 2.0 * hx
            lower_half = (split + hx) / 2.0
            upper_half = (hx - split) / 2.0
            lower_center = (split - hx) / 2.0
            upper_center = (split + hx) / 2.0
            lines.append(_geom_line(
                '%s_visual_negx' % name,
                (lower_half + visual_lower_grow, hy, hz),
                (lower_center, 0.0, 0.0), 0.0, group,
                material=top_material, rgba=top_rgba,
                contype=0, conaffinity=0, indent=indent))
            lines.append(_geom_line(
                '%s_visual_posx' % name, (upper_half, hy, hz),
                (upper_center, 0.0, 0.0), 0.0, group,
                material=bottom_material, rgba=bottom_rgba,
                contype=0, conaffinity=0, indent=indent))
        else:
            split = -hz + ratio * 2.0 * hz
            lower_half = (split + hz) / 2.0
            upper_half = (hz - split) / 2.0
            lower_center = (split - hz) / 2.0
            upper_center = (split + hz) / 2.0
            lines.append(_geom_line(
                '%s_visual_bottom' % name,
                (hx + visual_lower_grow, hy + visual_lower_grow, lower_half),
                (0.0, 0.0, lower_center), 0.0, group,
                material=bottom_material, rgba=bottom_rgba,
                contype=0, conaffinity=0, indent=indent))
            lines.append(_geom_line(
                '%s_visual_top' % name, (hx, hy, upper_half),
                (0.0, 0.0, upper_center), 0.0, group,
                material=top_material, rgba=top_rgba,
                contype=0, conaffinity=0, indent=indent))

    panels = box_panels(half, wall=wall, split_ratio=split_ratio)
    total_volume = sum(_panel_volume(panel[1]) for panel in panels)
    for suffix, size, pos, finish in panels:
        del finish
        lines.append(_geom_line(
            '%s_%s' % (name, suffix), size, pos,
            float(mass) * _panel_volume(size) / total_volume, group,
            rgba='0 0 0 0', friction=friction, solref=solref,
            contype=contype, conaffinity=conaffinity, indent=indent))
    return '\n'.join(lines)