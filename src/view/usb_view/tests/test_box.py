"""封口薄壁箱几何生成测试。"""

import re

from usb_view.constants import BIG_HALF, BOX_WALL, SKY_HALF
from usb_view.scene.box import box_panels, geoms_xml


def _extents(panels):
    low = [min(panel[2][axis] - panel[1][axis] for panel in panels) for axis in range(3)]
    high = [max(panel[2][axis] + panel[1][axis] for panel in panels) for axis in range(3)]
    return low, high


def _volume(panels):
    return sum(8.0 * panel[1][0] * panel[1][1] * panel[1][2] for panel in panels)


def test_big_box_is_closed_shell_with_fixed_outer_size():
    panels = box_panels(BIG_HALF)
    assert len(panels) == 6
    low, high = _extents(panels)
    assert low == [-BIG_HALF] * 3
    assert high == [BIG_HALF] * 3
    expected = (2.0 * BIG_HALF) ** 3 - (2.0 * BIG_HALF - 2.0 * BOX_WALL) ** 3
    assert abs(_volume(panels) - expected) < 1e-12


def test_sky_box_split_has_ten_panels_and_original_boundary():
    panels = box_panels(SKY_HALF, split_ratio=0.5)
    assert len(panels) == 10
    low, high = _extents(panels)
    assert low == [-SKY_HALF] * 3
    assert high == [SKY_HALF] * 3
    upper = [panel for panel in panels if panel[0] == 'front_upper'][0]
    lower = [panel for panel in panels if panel[0] == 'front_lower'][0]
    assert abs((lower[2][2] + lower[1][2]) - 0.0) < 1e-12
    assert abs((upper[2][2] - upper[1][2]) - 0.0) < 1e-12


def test_geoms_xml_visual_proxy_first_and_mass_sum():
    xml = geoms_xml('box', BIG_HALF, mass=0.6, top_material='red')
    lines = xml.splitlines()
    assert 'box_visual' in lines[0]
    assert 'mass="0.000000"' in lines[0]
    assert 'contype="0"' in lines[0] and 'conaffinity="0"' in lines[0]
    masses = [float(value) for value in re.findall(r'mass="([0-9.]+)"', xml)]
    assert abs(sum(masses) - 0.6) < 1e-5
    assert all('rgba="0 0 0 0"' in line for line in lines[1:])