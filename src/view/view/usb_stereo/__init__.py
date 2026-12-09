"""usb_stereo：把 usb_view 双目识别接入 ROS2 的 TargetFace 契约。

usb_view 复制件整包安装在 share/view/usb_view，库在其下的 usb_view/ 子目录；
这里把项目根加入 sys.path，使 ``from usb_view...`` 在 install 空间也可用。
"""

import os
import sys
from pathlib import Path

_ROOT = os.environ.get('USB_VIEW_ROOT')
if not _ROOT:
    try:
        from ament_index_python.packages import get_package_share_directory
        _ROOT = os.path.join(get_package_share_directory('view'), 'usb_view')
    except Exception:
        _ROOT = str(Path(__file__).resolve().parents[2] / 'usb_view')
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)
