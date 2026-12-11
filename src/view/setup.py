import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'view'

# usb_view 复制件按整包安装到 share/view/usb_view；其 Python 库由
# view.usb_stereo 在运行时把该目录加入 sys.path，不进入 setuptools packages。
setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config', 'r1_block'),
         glob('config/r1_block/*.yaml')),
        (os.path.join('share', package_name, 'config', 'usb_stereo'),
         glob('config/usb_stereo/*.yaml') + glob('config/usb_stereo/*.json')),
        (os.path.join('share', package_name, 'usb_view'),
         ['usb_view/README.md', 'usb_view/pyproject.toml', 'usb_view/start.sh']),
        (os.path.join('share', package_name, 'usb_view', 'usb_view'),
         glob('usb_view/usb_view/*.py')),
        (os.path.join('share', package_name, 'usb_view', 'usb_view', 'vision'),
         glob('usb_view/usb_view/vision/*.py')),
        (os.path.join('share', package_name, 'usb_view', 'usb_view', 'scene'),
         glob('usb_view/usb_view/scene/*.py')),
        (os.path.join('share', package_name, 'usb_view', 'usb_view', 'detection_ui'),
         glob('usb_view/usb_view/detection_ui/*.py')),
        (os.path.join('share', package_name, 'usb_view', 'config'),
         glob('usb_view/config/*.json')),
        (os.path.join('share', package_name, 'usb_view', 'scenes'),
         glob('usb_view/scenes/*.xml')),
        (os.path.join('share', package_name, 'usb_view', 'assets', 'textures'),
         glob('usb_view/assets/textures/*')),
        (os.path.join('share', package_name, 'usb_view', 'scripts'),
         glob('usb_view/scripts/*.py')),
        (os.path.join('share', package_name, 'usb_view', 'tests'),
         glob('usb_view/tests/*.py')),
        (os.path.join('share', package_name, 'usb_view', 'tests', 'golden'),
         glob('usb_view/tests/golden/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kangy',
    maintainer_email='kangy@todo.todo',
    description='视觉检测集合：red_quad、r1_block、usb_stereo、calib_board',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'red_quad_detector = view.red_quad.detector:main',
            'r1_block_detector = view.r1_block.block_detector:main',
            'usb_stereo_detector = view.usb_stereo.detector:main',
            'r1_block_preview = view.r1_block.preview_viewer:main',
            'calib_board_detector = view.calib_board.calib_board:main',
            'camera_tf_broadcaster = view.camera_tf_broadcaster:main',
            'check_sim_vision = view.check_sim_vision:main',
            'check_grab_4dof = view.check_grab_4dof:main',
            'check_handeye = view.check_handeye:main',
        ],
    },
)
