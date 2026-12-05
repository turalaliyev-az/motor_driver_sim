from glob import glob

from setuptools import setup

PKG = "robot_arm_manipulation"
setup(
    name=PKG,
    version="0.1.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PKG}"]),
        (f"share/{PKG}", ["package.xml"]),
        (f"share/{PKG}/config", glob("config/*.yaml")),
        (f"share/{PKG}/launch", glob("launch/*.py")),
        (f"share/{PKG}/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Lie qrupları ilə kinematika, dərinlik kamerası, pick-and-place",
    license="MIT",
    entry_points={
        "console_scripts": [
            f"world_sim = {PKG}.world_sim:main",
            f"pick_place = {PKG}.pick_place:main",
        ],
    },
)
