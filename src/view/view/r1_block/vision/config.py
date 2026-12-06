"""配置加载：把默认 vision.yaml 合并到一份可直接属性访问的结构里。"""
from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory



class Section(dict):
    """支持 cfg.camera.width 这种访问方式的嵌套字典。"""

    def __getattr__(self, item: str) -> Any:
        try:
            value = self[item]
        except KeyError as exc:  # pragma: no cover - 配置缺项时给出明确报错
            raise AttributeError(f"配置缺少字段: {item}") from exc
        return Section(value) if isinstance(value, dict) else value

    def __setattr__(self, key: str, value: Any) -> None:
        self[key] = value


def _deep_merge(base: dict, override: dict) -> dict:
    out = copy.deepcopy(base)
    for key, value in (override or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = value
    return out


def load_config(path: str | Path | None = None, overrides: dict | None = None) -> Section:
    """读取配置；overrides 用于命令行临时覆盖（支持 'a.b.c' 扁平键）。"""
    default_path = (Path(get_package_share_directory("view"))
                    / "config" / "r1_block" / "vision.yaml")
    raw = yaml.safe_load(default_path.read_text(encoding="utf-8"))
    if path:
        custom = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        raw = _deep_merge(raw, custom)
    if overrides:
        raw = _deep_merge(raw, _expand_dotted(overrides))
    return Section(raw)


def _expand_dotted(flat: dict) -> dict:
    nested: dict = {}
    for key, value in flat.items():
        parts = key.split(".")
        cursor = nested
        for part in parts[:-1]:
            cursor = cursor.setdefault(part, {})
        cursor[parts[-1]] = value
    return nested
