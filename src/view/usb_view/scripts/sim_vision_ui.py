#!/usr/bin/env python3
"""入口：同时启动 MuJoCo 仿真 UI 与双目检测 UI。"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from usb_view.sim_vision_ui import main

if __name__ == "__main__":
    main()
