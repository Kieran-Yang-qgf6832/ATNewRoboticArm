"""双目视觉识别: SGBM 视差 -> 点云 -> 3D 聚类/分层 -> 6DoF 位姿拟合 -> 分类。

输出每个可见物块的类别、位置、四元数与尺寸, 并生成标注图与 JSON。
仅使用左右目 RGB 图像 (双目), MuJoCo 真值只用于离线评估。

对外保持原 `usb_view.vision` 模块的全部公开符号, 内部实现按算法阶段拆分。
"""

from usb_view.config import (
    CAMERA_CONFIG_PATH,
    OUTPUTS_DIR,
    TEXTURED_SCENE_PATH,
    load_camera_config,
)
from usb_view.constants import BIG_HALF, BIG_HEIGHT, SKY_HALF
from usb_view.vision.candidates import (
    _build_big_candidate,
    _cached_cube_visibility,
    _cube_visibility,
    _det_polygon,
    _mask_inside_ratio,
    _merge_layer_clusters,
    _polygon_inside_ratio,
    _project_polygon,
    _projected_pixel_area,
    column_augment,
    detect_red_sky,
    filter_big_near_sky,
    filter_weak_big_detections,
    monocular_sky_candidates,
    snap_column_positions,
    validate_detection,
)
from usb_view.vision.clustering import (
    cluster_points,
    merge_blue_groups,
    segment_by_color,
    split_oversized_cluster,
    split_z_layers,
    voxel_group,
)
from usb_view.vision.common import (
    BIG_LAYER_BOUNDARY,
    BIG_XY_SPAN_MIN,
    CLUSTER_CELL,
    CLUSTER_MIN_POINTS,
    COLUMN_MAX_OFFSET,
    COLUMN_MIN_MASK_PIXELS,
    COLUMN_MIN_POINTS,
    COLUMN_RADIUS,
    FIT_ITERATIONS,
    FIT_MAX_POINTS,
    PIXEL_SAMPLES,
    PIXEL_STRIDE,
    ROI_EDGE_MARGIN,
    ROI_LEFT_MARGIN,
    SINGLE_BIG_SPAN,
    SKY_MAX_SPAN,
    SKY_MERGE_GAP,
    SKY_MIN_POINTS,
    SKY_MIN_REP_POINTS,
    SKY_XY_SPAN_MIN,
    VALIDATE_MIN_COVERAGE,
    VALIDATE_MIN_INSIDE,
    VALIDATE_MIN_PIXELS,
    VOXEL_SIZE,
    WORLD_XY_LIMIT,
    _percentile_pair_1d,
    _percentile_pair_axis0,
    big_layer_ranges,
)
from usb_view.vision.detection import Detection, build_detection, suppress_duplicates
from usb_view.vision.ground import (
    DEFAULT_GREEN_RANGES,
    GroundCenter,
    detect_ground_center,
    green_mask,
    pixel_to_ground,
)
# io 依赖 mujoco，ROS 检测节点只走 pipeline/stereo，按需加载避免系统 Python
# 必须为纯图像检测也安装 mujoco。用法 ``from usb_view.vision import truth_states``
# 仍保持原接口。
_IO_NAMES = frozenset({
    "ANNOTATED_PNG", "RESULT_JSON", "SCENE_PATH", "load_scene", "main",
    "save_outputs", "truth_states",
})


def __getattr__(name):
    if name in _IO_NAMES:
        from usb_view.vision import io
        return getattr(io, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


from usb_view.vision.pipeline import recognize  # noqa: E402
from usb_view.vision.pose import (
    dense_plane_offset,
    estimate_pose,
    face_midpoint,
    fit_vertical_plane,
    make_quaternion,
)
from usb_view.vision.stereo import (
    StereoRig,
    color_masks,
    compute_disparity,
    compute_disparity_roi,
    masked_points,
)