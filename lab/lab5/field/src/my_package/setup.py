from glob import glob

from setuptools import setup


setup(
    name="my_package",
    version="0.0.0",
    packages=["my_package"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/my_package"]),
        ("share/my_package", ["package.xml"]),
        ("share/my_package/launch", glob("launch/*.launch.py")),
        ("share/my_package/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="student",
    maintainer_email="student@todo.todo",
    description="Drive the Create 2 maze from A and map AprilTags during the run.",
    license="TODO: License declaration",
    entry_points={
        "console_scripts": [
            "lab5_tag_turn = my_package.lab5_tag_turn:main",
            "lab5_tag_turn_mux = my_package.lab5_safe_mux:tag_turn_main",
            "obstacle_avoidance_light = my_package.obstacle_avoidance_light:main",
        ]
    },
)
