"""最新左右目图像缓存：检测循环只取当前最新一对，不保留历史队列。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class StereoPair:
    left: Any
    right: Any
    frame_age_s: float
    skew_s: float


class LatestStereoPairBuffer:
    def __init__(self) -> None:
        self._left = None
        self._right = None
        self._left_stamp_ns: int | None = None
        self._right_stamp_ns: int | None = None
        self._processed_left_ns: int | None = None
        self._processed_right_ns: int | None = None
        self.dropped_pairs = 0
        self.last_drop_reason = ''

    @staticmethod
    def _stamp_ns(msg: Any) -> int:
        stamp = msg.header.stamp
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def update_left(self, msg: Any) -> None:
        self._left = msg
        self._left_stamp_ns = self._stamp_ns(msg)

    def update_right(self, msg: Any) -> None:
        self._right = msg
        self._right_stamp_ns = self._stamp_ns(msg)

    def latest_left_stamp_ns(self) -> int | None:
        return self._left_stamp_ns

    def note_drop(self, reason: str) -> None:
        self._drop(reason)

    def _drop(self, reason: str) -> None:
        self.dropped_pairs += 1
        self.last_drop_reason = reason

    def take(self, *, max_skew_s: float, max_age_s: float | None = None) -> StereoPair | None:
        if self._left is None or self._right is None:
            return None
        left_ns = self._left_stamp_ns
        right_ns = self._right_stamp_ns
        if not left_ns or not right_ns:
            self._drop('zero-stamp')
            return None
        skew_s = abs(left_ns - right_ns) / 1e9
        if skew_s > max_skew_s:
            self._drop('skew')
            return None
        newest_ns = max(left_ns, right_ns)
        frame_age_s = (newest_ns - left_ns) / 1e9
        if max_age_s is not None and frame_age_s > max_age_s:
            self._drop('age')
            return None
        if (left_ns, right_ns) == (self._processed_left_ns, self._processed_right_ns):
            return None
        self._processed_left_ns = left_ns
        self._processed_right_ns = right_ns
        return StereoPair(self._left, self._right, frame_age_s, skew_s)