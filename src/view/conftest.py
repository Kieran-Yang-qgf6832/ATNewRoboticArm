"""源码树测试：让 usb_view 复制件里的 Python 包优先于同名项目目录。"""

import sys
from pathlib import Path

_USB_VIEW_ROOT = Path(__file__).resolve().parent / 'usb_view'
if str(_USB_VIEW_ROOT) not in sys.path:
    sys.path.insert(0, str(_USB_VIEW_ROOT))
