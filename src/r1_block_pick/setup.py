from glob import glob

from setuptools import find_packages, setup

setup(
    name="r1_block_pick",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/r1_block_pick"]),
        ("share/r1_block_pick", ["package.xml"]),
        ("share/r1_block_pick/config", glob("config/*.yaml")),
        ("share/r1_block_pick/launch", glob("launch/*.launch.py")),
    ],
    entry_points={"console_scripts": [
        "block_detector = r1_block_pick.block_detector:main",
        "block_preview = r1_block_pick.preview_viewer:main",
    ]},
)