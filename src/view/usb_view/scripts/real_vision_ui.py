#!/usr/bin/env python3
"""入口：实机双目检测 UI / 预览 / headless。"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from usb_view.real_ui import main

if __name__ == "__main__":
    main()