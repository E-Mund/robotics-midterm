from glob import glob

from setuptools import find_packages, setup

package_name = "rescue"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/models", glob("models/*.onnx")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/worlds", glob("worlds/*.world")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ethan",
    maintainer_email="ewm58972@uga.edu",
    description="TODO: Package description",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "sub = rescue.sub:main",
            "btree = rescue.btree:main",
            "human_detector = rescue.human_detector:main",
            "map_merge = rescue.map_merge:main",
        ],
    },
)
