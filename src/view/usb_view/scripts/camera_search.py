#!/usr/bin/env python3
"""入口：搜索双目相机安装点。"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from usb_view.camera_search import main

if __name__ == "__main__":
    main()