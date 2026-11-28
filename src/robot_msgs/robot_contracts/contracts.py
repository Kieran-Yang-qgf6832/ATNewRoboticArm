"""加载 robot_msgs 包内的跨语言接口契约。"""

from functools import lru_cache
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


@lru_cache(maxsize=1)
def load_contracts():
    share = Path(get_package_share_directory("robot_msgs"))
    return yaml.safe_load((share / "contracts.yaml").read_text(encoding="utf-8"))


TOPICS = load_contracts()["topics"]
PARAMS = load_contracts()["params"]
