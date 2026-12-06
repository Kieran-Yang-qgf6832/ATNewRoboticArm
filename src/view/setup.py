import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'view'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kangy',
    maintainer_email='kangy@todo.todo',
    description='视觉检测集合：red_quad、r1_block、calib_board',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'red_quad_detector = view.red_quad.detector:main',
            'r1_block_detector = view.r1_block.block_detector:main',
            'r1_block_preview = view.r1_block.preview_viewer:main',
            'calib_board_detector = view.calib_board.calib_board:main',
            'camera_tf_broadcaster = view.camera_tf_broadcaster:main',
            'check_sim_vision = view.check_sim_vision:main',
            'check_grab_4dof = view.check_grab_4dof:main',
            'check_handeye = view.check_handeye:main',
        ],
    },
)
