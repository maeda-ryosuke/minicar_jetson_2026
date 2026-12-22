from glob import glob

from setuptools import find_packages, setup


package_name = "runmode_publisher"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="maronmaeda",
    maintainer_email="maronmaeda@users.noreply.github.com",
    description="走行モード (RUN / SAFETY / PARKING / PARKING_END) を /run_mode に出す",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "runmode_publisher = runmode_publisher.runmode_publisher_node:main",
        ],
    },
)
