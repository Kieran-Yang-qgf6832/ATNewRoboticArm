"""实机双目采集、标定参数加载与世界系配置。"""

import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from usb_view.config import PROJECT_ROOT
from usb_view.geometry import matrix_to_quat_wxyz
from usb_view.vision.stereo import (
    DEFAULT_BLUE_RANGES,
    DEFAULT_RED_RANGES,
    SGBM_BLOCK_SIZE,
    SGBM_NUM_DISPARITIES,
)

DEFAULT_CALIBRATION_PATH = "config/stereo_calibration.json"
UVC_PROPERTIES = {
    "auto_exposure": cv2.CAP_PROP_AUTO_EXPOSURE,
    "exposure": cv2.CAP_PROP_EXPOSURE,
    "auto_white_balance": cv2.CAP_PROP_AUTO_WB,
    "gain": cv2.CAP_PROP_GAIN,
    "brightness": cv2.CAP_PROP_BRIGHTNESS,
    "contrast": cv2.CAP_PROP_CONTRAST,
    "saturation": cv2.CAP_PROP_SATURATION,
}


def resolve_project_path(value):
    """把配置中的相对路径按项目根目录展开。"""
    path = Path(value)
    return path if path.is_absolute() else PROJECT_ROOT / path


def load_real_config(path):
    with open(path, "r", encoding="utf-8") as handle:
        config = json.load(handle)
    validate_real_config(config)
    return config


def _positive_int(config, key, default=None):
    value = config.get(key, default)
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise ValueError(f"camera_real.json: {key} 必须是正整数")
    return value


def _positive_float(config, key, default):
    value = config.get(key, default)
    if not isinstance(value, (int, float)) or isinstance(value, bool) or value <= 0:
        raise ValueError(f"camera_real.json: {key} 必须是正数")
    return float(value)


def _validate_hsv_ranges(name, ranges):
    if not isinstance(ranges, (list, tuple)) or not ranges:
        raise ValueError(f"camera_real.json: color.{name} 必须是非空范围列表")
    validated = []
    for item in ranges:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise ValueError(f"camera_real.json: color.{name} 每项必须是 [low, high]")
        low, high = item
        if len(low) != 3 or len(high) != 3:
            raise ValueError(f"camera_real.json: color.{name} 的上下限必须各含 3 个分量")
        low = tuple(int(v) for v in low)
        high = tuple(int(v) for v in high)
        if not (0 <= low[0] <= 180 and 0 <= high[0] <= 180):
            raise ValueError(f"camera_real.json: color.{name} 色相必须在 0..180")
        if any(not 0 <= v <= 255 for v in low[1:] + high[1:]):
            raise ValueError(f"camera_real.json: color.{name} 饱和度/亮度必须在 0..255")
        if any(lo > hi for lo, hi in zip(low, high)):
            raise ValueError(f"camera_real.json: color.{name} 的 low 不能大于 high")
        validated.append((low, high))
    return tuple(validated)


def validate_real_config(config):
    """校验与采集直接相关的字段, 外参与标定在启动检测时再校验。"""
    for key in ("left_device", "right_device"):
        value = config.get(key)
        if not isinstance(value, str) or not value:
            raise ValueError(f"camera_real.json: {key} 必须是非空设备路径")
    _positive_int(config, "width")
    _positive_int(config, "height")
    _positive_float(config, "fps", 30.0)
    fourcc = config.get("fourcc", "YUYV")
    if not isinstance(fourcc, str) or len(fourcc) != 4:
        raise ValueError("camera_real.json: fourcc 必须是 4 字符, 例如 YUYV")
    uvc = config.get("uvc") or {}
    if not isinstance(uvc, dict):
        raise ValueError("camera_real.json: uvc 必须是对象")
    for key, value in uvc.items():
        if key not in UVC_PROPERTIES:
            raise ValueError(f"camera_real.json: 不支持的 uvc 字段 {key}")
        if value is not None and not isinstance(value, (int, float)):
            raise ValueError(f"camera_real.json: uvc.{key} 必须是数字或 null")
    _positive_float(config, "max_frame_skew_ms", 100.0)
    attempts = config.get("reconnect_attempts", 5)
    if not isinstance(attempts, int) or isinstance(attempts, bool) or attempts < 1:
        raise ValueError("camera_real.json: reconnect_attempts 必须是正整数")
    _positive_float(config, "reconnect_interval_s", 0.5)


def _as_array(value, shape, name):
    if value is None:
        raise ValueError(f"标定文件: 缺少 {name}")
    array = np.asarray(value, dtype=float)
    if array.shape != shape:
        raise ValueError(f"标定文件: {name} 形状应为 {shape}, 实际为 {array.shape}")
    if not np.isfinite(array).all():
        raise ValueError(f"标定文件: {name} 包含非有限值")
    return array


def _as_distortion(value, name):
    if value is None:
        raise ValueError(f"标定文件: 缺少 {name}")
    array = np.asarray(value, dtype=float).ravel()
    if array.size < 4:
        raise ValueError(f"标定文件: {name} 至少需要 4 个畸变系数")
    if not np.isfinite(array).all():
        raise ValueError(f"标定文件: {name} 包含非有限值")
    return array


def _validate_rotation(matrix, name):
    if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-3):
        raise ValueError(f"{name} 不是正交旋转矩阵")
    if np.linalg.det(matrix) <= 0:
        raise ValueError(f"{name} 行列式必须为正")


class StereoCalibration:
    """从 OpenCV 标准双目标定 JSON 构建运行时校正参数。"""

    def __init__(self, payload, image_size):
        width, height = (int(image_size[0]), int(image_size[1]))
        size = payload.get("image_size")
        if not isinstance(size, (list, tuple)) or len(size) != 2:
            raise ValueError("标定文件: image_size 必须是 [width, height]")
        if (int(size[0]), int(size[1])) != (width, height):
            raise ValueError(
                "标定文件: image_size 与采集分辨率不一致 "
                f"({size[0]}x{size[1]} vs {width}x{height})"
            )
        left = payload.get("left") or {}
        right = payload.get("right") or {}
        stereo = payload.get("stereo") or {}
        self.K_left = _as_array(left.get("K"), (3, 3), "left.K")
        self.K_right = _as_array(right.get("K"), (3, 3), "right.K")
        self.D_left = _as_distortion(left.get("D"), "left.D")
        self.D_right = _as_distortion(right.get("D"), "right.D")
        self.R = _as_array(stereo.get("R"), (3, 3), "stereo.R")
        t_value = stereo.get("T")
        if t_value is None:
            raise ValueError("标定文件: 缺少 stereo.T")
        self.T = np.asarray(t_value, dtype=float).reshape(-1)
        if self.T.size != 3 or not np.isfinite(self.T).all():
            raise ValueError("标定文件: stereo.T 必须是 3 个有限值")
        self.R1 = _as_array(stereo.get("R1"), (3, 3), "stereo.R1")
        self.R2 = _as_array(stereo.get("R2"), (3, 3), "stereo.R2")
        self.P1 = _as_array(stereo.get("P1"), (3, 4), "stereo.P1")
        self.P2 = _as_array(stereo.get("P2"), (3, 4), "stereo.P2")
        _validate_rotation(self.R, "stereo.R")
        _validate_rotation(self.R1, "stereo.R1")
        _validate_rotation(self.R2, "stereo.R2")
        if min(self.P1[0, 0], self.P1[1, 1], self.P2[0, 0], self.P2[1, 1]) <= 0:
            raise ValueError("标定文件: P1/P2 的焦距必须为正")
        self.fx = float(self.P1[0, 0])
        self.fy = float(self.P1[1, 1])
        self.cx = float(self.P1[0, 2])
        self.cy = float(self.P1[1, 2])
        self.baseline = abs(float(self.P2[0, 3] / self.P2[0, 0]))
        if not 0.005 <= self.baseline <= 5.0:
            raise ValueError(f"标定文件: 基线异常 ({self.baseline:.4f} m)")
        self.width = width
        self.height = height
        self._left_maps = cv2.initUndistortRectifyMap(
            self.K_left,
            self.D_left,
            self.R1,
            self.P1[:, :3],
            (width, height),
            cv2.CV_32FC1,
        )
        self._right_maps = cv2.initUndistortRectifyMap(
            self.K_right,
            self.D_right,
            self.R2,
            self.P2[:, :3],
            (width, height),
            cv2.CV_32FC1,
        )
        grid_x, grid_y = np.meshgrid(
            np.arange(width, dtype=np.float32),
            np.arange(height, dtype=np.float32),
        )
        self._identity_rectify = all(
            np.allclose(maps[0], grid_x, atol=1e-9)
            and np.allclose(maps[1], grid_y, atol=1e-9)
            for maps in (self._left_maps, self._right_maps)
        )

    def rectify(self, left, right):
        if left.shape[:2] != (self.height, self.width):
            raise ValueError("左目图像尺寸与标定分辨率不一致")
        if right.shape[:2] != (self.height, self.width):
            raise ValueError("右目图像尺寸与标定分辨率不一致")
        if self._identity_rectify:
            return left, right
        return (
            cv2.remap(left, *self._left_maps, cv2.INTER_LINEAR),
            cv2.remap(right, *self._right_maps, cv2.INTER_LINEAR),
        )


def load_stereo_calibration(path, image_size):
    target = resolve_project_path(path)
    if not target.exists():
        raise FileNotFoundError(
            f"标定文件不存在: {target}。请先完成双目标定并导出标准 JSON"
        )
    with open(target, "r", encoding="utf-8") as handle:
        payload = json.load(handle)
    return StereoCalibration(payload, image_size)


def build_rig_config(real_config, calibration):
    """把标定与 T_world_cam 合成为 StereoRig 所需的相机配置。"""
    matrix = real_config.get("T_world_cam")
    if matrix is None:
        raise ValueError("camera_real.json: 检测模式必须提供 T_world_cam")
    transform = _as_array(matrix, (4, 4), "T_world_cam")
    if not np.allclose(transform[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6):
        raise ValueError("camera_real.json: T_world_cam 最后一行必须是 [0,0,0,1]")
    rotation_cv = transform[:3, :3]
    _validate_rotation(rotation_cv, "T_world_cam")
    rotation_gl = rotation_cv @ np.diag([1.0, -1.0, -1.0])
    translation = transform[:3, 3]
    midpoint = translation + rotation_gl @ np.array(
        [calibration.baseline / 2.0, 0.0, 0.0]
    )
    return {
        "image_width": int(real_config["width"]),
        "image_height": int(real_config["height"]),
        "baseline": calibration.baseline,
        "fx": calibration.fx,
        "fy": calibration.fy,
        "cx": calibration.cx,
        "cy": calibration.cy,
        "position": midpoint.tolist(),
        "quaternion_wxyz": matrix_to_quat_wxyz(rotation_gl),
    }


def build_detection_params(real_config):
    color = real_config.get("color") or {}
    red_ranges = _validate_hsv_ranges(
        "red_ranges", color.get("red_ranges", DEFAULT_RED_RANGES)
    )
    blue_ranges = _validate_hsv_ranges(
        "blue_ranges", color.get("blue_ranges", DEFAULT_BLUE_RANGES)
    )
    sgbm = real_config.get("sgbm") or {}
    num_disparities = int(sgbm.get("num_disparities", SGBM_NUM_DISPARITIES))
    block_size = int(sgbm.get("block_size", SGBM_BLOCK_SIZE))
    if num_disparities <= 0 or num_disparities % 16:
        raise ValueError("camera_real.json: sgbm.num_disparities 必须是 16 的正整数倍")
    if block_size < 3 or block_size % 2 == 0:
        raise ValueError("camera_real.json: sgbm.block_size 必须是 >=3 的奇数")
    width = int(real_config.get("width", 0))
    if width and num_disparities >= width:
        raise ValueError("camera_real.json: sgbm.num_disparities 必须小于图像宽度")
    return {
        "color": {"red_ranges": red_ranges, "blue_ranges": blue_ranges},
        "sgbm": {
            "num_disparities": num_disparities,
            "block_size": block_size,
        },
    }


def _apply_uvc_controls(cap, uvc):
    for key, value in (uvc or {}).items():
        if value is None:
            continue
        prop = UVC_PROPERTIES.get(key)
        if prop is None:
            continue
        cap.set(prop, float(value))


class _CameraStream:
    """单路 USB 相机采集线程: 持续取最新帧, 断流时有限次重连。"""

    def __init__(self, name, device, config):
        self.name = name
        self.device = device
        self.width = int(config["width"])
        self.height = int(config["height"])
        self.fps_target = float(config.get("fps", 30.0))
        self.fourcc = str(config.get("fourcc", "YUYV"))
        self.uvc = config.get("uvc") or {}
        self.reconnect_attempts = int(config.get("reconnect_attempts", 5))
        self.reconnect_interval = float(config.get("reconnect_interval_s", 0.5))
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._cap = None
        self._frame = None
        self._stamp = None
        self._seq = 0
        self._online = False
        self._error = None
        self._fatal = False
        self._stamps = []

    def _open(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return None, None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps_target)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        _apply_uvc_controls(cap, self.uvc)
        ok, frame = cap.read()
        if not ok or frame is None or frame.shape[:2] != (self.height, self.width):
            cap.release()
            return None, None
        return cap, frame

    def start(self):
        try:
            cap, frame = self._open()
        except Exception as exc:
            raise RuntimeError(
                f"{self.name} 相机初始化失败: {self.device} ({exc})"
            ) from exc
        if cap is None or frame is None:
            raise RuntimeError(
                f"{self.name} 相机无法打开或读取: {self.device}。"
                "若另一目正常，请检查两颗相机是否接在同一个 USB HUB 上"
                "（USB2 HUB 同时只允许一路等时传输时会出现该现象）。"
            )
        if frame.shape[:2] != (self.height, self.width):
            cap.release()
            raise RuntimeError(
                f"{self.name} 相机实际分辨率 {frame.shape[1]}x{frame.shape[0]} "
                f"与配置 {self.width}x{self.height} 不一致"
            )
        self._cap = cap
        self._publish(frame)
        self._thread = threading.Thread(
            target=self._run, name=f"capture-{self.name}", daemon=True
        )
        self._thread.start()

    def _publish(self, frame_bgr):
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        now = time.perf_counter()
        with self._lock:
            self._frame = rgb
            self._stamp = now
            self._seq += 1
            self._online = True
            self._stamps.append(now)
            if len(self._stamps) > 60:
                del self._stamps[:-60]

    def _run(self):
        cap = self._cap
        failures = 0
        while not self._stop.is_set():
            try:
                ok, frame = cap.read()
            except Exception:
                ok, frame = False, None
            if ok and frame is not None:
                self._publish(frame)
                failures = 0
                continue
            cap.release()
            with self._lock:
                self._online = False
            while not self._stop.is_set() and failures < self.reconnect_attempts:
                failures += 1
                time.sleep(self.reconnect_interval)
                try:
                    cap, frame = self._open()
                except Exception:
                    cap, frame = None, None
                if cap is not None and frame is not None:
                    self._cap = cap
                    self._publish(frame)
                    failures = 0
                    break
            if self._stop.is_set():
                break
            if failures >= self.reconnect_attempts:
                with self._lock:
                    self._error = f"{self.name} 相机重连失败: {self.device}"
                    self._fatal = True
                break

    def snapshot(self):
        with self._lock:
            return (
                self._frame,
                self._stamp,
                self._seq,
                self._online,
                self._error,
                self._fatal,
            )

    def status(self):
        with self._lock:
            fps = 0.0
            if len(self._stamps) > 1:
                span = self._stamps[-1] - self._stamps[0]
                fps = (len(self._stamps) - 1) / span if span > 1e-6 else 0.0
            return {
                "online": self._online,
                "fps": fps,
                "error": self._error,
                "fatal": self._fatal,
            }

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        with self._lock:
            self._online = False


class RealStereoCapture:
    """双 USB 相机实时采集: 双线程取流, 按最近时间戳配对。"""

    def __init__(self, config):
        validate_real_config(config)
        self.max_frame_skew_ms = float(config.get("max_frame_skew_ms", 100.0))
        self.left = _CameraStream("left", config["left_device"], config)
        self.right = _CameraStream("right", config["right_device"], config)
        self._last_submitted_left = -1
        self._last_submitted_right = -1

    def start(self):
        self.left.start()
        try:
            self.right.start()
        except Exception:
            self.left.close()
            raise

    def _paired_snapshot(self):
        left, left_stamp, left_seq, left_online, left_error, left_fatal = (
            self.left.snapshot()
        )
        right, right_stamp, right_seq, right_online, right_error, right_fatal = (
            self.right.snapshot()
        )
        fatal = left_error if left_fatal else right_error if right_fatal else None
        if fatal:
            raise RuntimeError(fatal)
        if not (left_online and right_online) or left is None or right is None:
            return None
        if abs(left_stamp - right_stamp) * 1000.0 > self.max_frame_skew_ms:
            return None
        return left, right, left_stamp, right_stamp, left_seq, right_seq

    def latest_pair(self):
        pair = self._paired_snapshot()
        if pair is None:
            return None
        return pair[:4]

    def latest_new_pair(self):
        """只在任一路出现新帧时返回, 避免同一对帧重复提交。"""
        pair = self._paired_snapshot()
        if pair is None:
            return None
        left, right, left_stamp, right_stamp, left_seq, right_seq = pair
        if (
            left_seq == self._last_submitted_left
            and right_seq == self._last_submitted_right
        ):
            return None
        self._last_submitted_left = left_seq
        self._last_submitted_right = right_seq
        return left, right, left_stamp, right_stamp

    def status(self):
        return {"left": self.left.status(), "right": self.right.status()}

    def close(self):
        self.left.close()
        self.right.close()