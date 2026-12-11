"""检测子进程调度: 共享内存传图, 多进程轮流处理帧。"""

import multiprocessing as mp
import os
import time
from multiprocessing import shared_memory

import cv2
import numpy as np

from usb_view import vision as vr
from usb_view.ordering import assign_labels

DETECT_WORKERS = 3
HEADLESS_DETECT_WORKERS = 4
ADAPTIVE_MAX_WORKERS = 4
DETECT_THREADS = int(os.environ.get("USB_VIEW_DETECT_THREADS", "4"))


def adaptive_worker_count(big_count, sky_count):
    """按场景块数选择检测进程数: <=2 用 2, 3-6 用 3, >=7 用 4。"""
    blocks = max(0, int(big_count)) + max(0, int(sky_count))
    if blocks <= 2:
        return 2
    if blocks <= 6:
        return 3
    return ADAPTIVE_MAX_WORKERS


def _preferred_cpus():
    """选择最高主频的核心(性能核), 失败时返回 None。"""
    try:
        cpus = sorted(os.sched_getaffinity(0))
        freqs = []
        for cpu in cpus:
            path = f"/sys/devices/system/cpu/cpu{cpu}/cpufreq/cpuinfo_max_freq"
            with open(path, "r", encoding="utf-8") as handle:
                freqs.append((int(handle.read()), cpu))
        top = max(freq for freq, _ in freqs)
        return {cpu for freq, cpu in freqs if freq == top} or None
    except Exception:
        return None


class ViewDetection:
    """跨进程回传的轻量检测结果。"""

    __slots__ = ("category", "position", "quaternion", "size", "bbox", "label")

    def __init__(self, category, position, quaternion, size, bbox):
        self.category = category
        self.position = np.asarray(position, dtype=float)
        self.quaternion = list(quaternion)
        self.size = list(size)
        self.bbox = tuple(int(v) for v in bbox)
        # 由 MultiProcessDetector 统一按类别 + 位置顺序写入（big_0 / sky_0 ...）。
        self.label = ""


def _detector_worker(
    index,
    camera_config,
    height,
    width,
    names,
    free_flag,
    task_queue,
    result_send,
    worker_cpus=None,
    detect_params=None,
):
    cpus = os.environ.get("USB_VIEW_DETECT_CPUS")
    if cpus:
        try:
            allowed = set()
            for part in cpus.split(","):
                if "-" in part:
                    low, high = part.split("-")
                    allowed.update(range(int(low), int(high) + 1))
                else:
                    allowed.add(int(part))
            os.sched_setaffinity(0, allowed)
        except (OSError, ValueError):
            pass
    elif worker_cpus:
        try:
            os.sched_setaffinity(0, set(worker_cpus))
        except OSError:
            pass
    cv2.setNumThreads(DETECT_THREADS)
    rig = vr.StereoRig(camera_config)
    image_bytes = height * width * 3
    left_shm = shared_memory.SharedMemory(name=names[0])
    right_shm = shared_memory.SharedMemory(name=names[1])
    left_view = np.ndarray(
        (height, width, 3), dtype=np.uint8, buffer=left_shm.buf[:image_bytes]
    )
    right_view = np.ndarray(
        (height, width, 3), dtype=np.uint8, buffer=right_shm.buf[:image_bytes]
    )
    try:
        while True:
            job = task_queue.get()
            if job is None:
                break
            generation, frame_id, submit_time = job
            left = left_view.copy()
            right = right_view.copy()
            free_flag.value = 1
            start_time = time.perf_counter()
            detections, _, _ = vr.recognize(
                None, None, rig, images=(left, right), params=detect_params
            )
            done_time = time.perf_counter()
            payload = [
                (
                    det.category,
                    np.asarray(det.position, dtype=float).tolist(),
                    list(det.quaternion),
                    list(det.size),
                    cv2.boundingRect(det.mask),
                )
                for det in detections
            ]
            result_send.send(
                (
                    index,
                    generation,
                    frame_id,
                    submit_time,
                    start_time,
                    done_time,
                    payload,
                )
            )
    finally:
        left_shm.close()
        right_shm.close()


class MultiProcessDetector:
    """多个检测子进程轮流处理帧, 图像经共享内存零拷贝传递。"""

    def __init__(
        self,
        camera_config,
        height,
        width,
        workers=DETECT_WORKERS,
        ordered=True,
        worker_cpus=None,
        detect_params=None,
    ):
        self._height = int(height)
        self._width = int(width)
        self._workers = int(workers)
        self._detect_params = detect_params or {}
        # UI 编号与 ROS 的 select_by_order 共用同一套排序；近/远分组用
        # detect_params 的 zone_center，独立 UI 没传时不分组，只按 z/y/x。
        zone_center = self._detect_params.get("zone_center")
        self._label_zone = None if zone_center is None else tuple(zone_center)
        self._ordered = bool(ordered)
        self._worker_cpus = tuple(worker_cpus) if worker_cpus else None
        self._results = {}
        self._completed = []
        self._next_frame = 1
        self._saved_affinity = os.sched_getaffinity(0)
        if self._worker_cpus is None:
            self._worker_cpus = tuple(sorted(self._saved_affinity))
        preferred = _preferred_cpus()
        if preferred:
            try:
                os.sched_setaffinity(0, preferred)
            except OSError:
                pass
        self._ctx = mp.get_context("spawn")
        image_bytes = self._height * self._width * 3
        self._shms = []
        self._task_queues = []
        self._free_flags = []
        self._result_recv = []
        self._result_send = []
        self._procs = []
        self._generation = 0
        self._next_worker = 0
        self._frame_id = 0
        self._latest = []
        self._latest_frame = -1
        self.latest_frame_id = -1
        self.latest_submit_time = None
        self.latest_start_time = None
        self.latest_done_time = None
        for index in range(self._workers):
            left_shm = shared_memory.SharedMemory(create=True, size=image_bytes)
            right_shm = shared_memory.SharedMemory(create=True, size=image_bytes)
            free_flag = self._ctx.Value("b", 1, lock=False)
            task_queue = self._ctx.Queue(maxsize=1)
            result_recv, result_send = self._ctx.Pipe(duplex=False)
            process = self._ctx.Process(
                target=_detector_worker,
                args=(
                    index,
                    camera_config,
                    self._height,
                    self._width,
                    (left_shm.name, right_shm.name),
                    free_flag,
                    task_queue,
                    result_send,
                    self._worker_cpus,
                    self._detect_params,
                ),
                daemon=True,
            )
            process.start()
            result_send.close()
            self._shms.append((left_shm, right_shm))
            self._free_flags.append(free_flag)
            self._task_queues.append(task_queue)
            self._result_recv.append(result_recv)
            self._procs.append(process)

    @property
    def workers(self):
        return self._workers

    def _make_detections(self, payload):
        """把子进程回传的轻量结果转成 ViewDetection，并统一写入类别序号标签。"""
        detections = [ViewDetection(*item) for item in payload]
        assign_labels(detections, self._label_zone)
        return detections

    def submit(self, left, right):
        self._drain()
        for offset in range(self._workers):
            index = (self._next_worker + offset) % self._workers
            if not self._free_flags[index].value:
                continue
            left_shm, right_shm = self._shms[index]
            left_view = np.ndarray(
                (self._height, self._width, 3),
                dtype=np.uint8,
                buffer=left_shm.buf[: left.nbytes],
            )
            right_view = np.ndarray(
                (self._height, self._width, 3),
                dtype=np.uint8,
                buffer=right_shm.buf[: right.nbytes],
            )
            np.copyto(left_view, left)
            np.copyto(right_view, right)
            self._frame_id += 1
            submit_time = time.perf_counter()
            self._free_flags[index].value = 0
            try:
                self._task_queues[index].put_nowait(
                    (self._generation, self._frame_id, submit_time)
                )
            except Exception:
                self._free_flags[index].value = 1
                continue
            self._next_worker = (index + 1) % self._workers
            return True
        return False

    def _drain(self):
        for process in self._procs:
            if not process.is_alive():
                raise RuntimeError("检测进程异常退出")
        for result_recv in self._result_recv:
            while result_recv.poll():
                (
                    index,
                    generation,
                    frame_id,
                    submit_time,
                    start_time,
                    done_time,
                    payload,
                ) = result_recv.recv()
                if generation != self._generation:
                    continue
                record = (frame_id, payload, submit_time, start_time, done_time)
                if self._ordered:
                    self._results[frame_id] = (
                        payload,
                        submit_time,
                        start_time,
                        done_time,
                    )
                    continue
                self._completed.append(record)
                if frame_id <= self._latest_frame:
                    continue
                self._latest_frame = frame_id
                self.latest_frame_id = frame_id
                self._latest = self._make_detections(payload)
                self.latest_submit_time = submit_time
                self.latest_start_time = start_time
                self.latest_done_time = done_time

    def completed(self):
        """返回自上次调用以来所有完成的检测结果, 按完成顺序。"""
        self._drain()
        records = self._completed
        self._completed = []
        return records

    def latest(self):
        self._drain()
        if self._ordered:
            if self._next_frame not in self._results and self._results:
                oldest = min(self._results)
                if oldest > self._next_frame + 8:
                    self._next_frame = oldest
            if self._next_frame in self._results:
                payload, submit_time, start_time, done_time = self._results.pop(
                    self._next_frame
                )
                self._next_frame += 1
                self.latest_frame_id = self._next_frame - 1
                self._latest = self._make_detections(payload)
                self.latest_submit_time = submit_time
                self.latest_start_time = start_time
                self.latest_done_time = done_time
        return self._latest

    def clear(self):
        self._generation += 1
        self._latest = []
        self._latest_frame = -1
        self.latest_frame_id = -1
        self._results = {}
        self._completed = []
        self._next_frame = self._frame_id + 1
        self.latest_submit_time = None
        self.latest_start_time = None
        self.latest_done_time = None

    def close(self):
        for task_queue in self._task_queues:
            try:
                task_queue.put(None)
            except Exception:
                pass
        for process in self._procs:
            process.join(timeout=2.0)
            if process.is_alive():
                process.terminate()
        for result_recv in self._result_recv:
            result_recv.close()
        for left_shm, right_shm in self._shms:
            left_shm.close()
            right_shm.close()
            try:
                left_shm.unlink()
                right_shm.unlink()
            except FileNotFoundError:
                pass
        self._procs = []
        self._task_queues = []
        self._result_recv = []
        self._shms = []
        try:
            os.sched_setaffinity(0, self._saved_affinity)
        except OSError:
            pass