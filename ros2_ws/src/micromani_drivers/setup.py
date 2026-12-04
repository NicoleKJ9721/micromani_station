from setuptools import setup

package_name = "micromani_drivers"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/station.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="KJ",
    maintainer_email="kj@example.invalid",
    description="MC600 / PGEA 驱动、安全监督、遥操作映射与 PICO 桥接节点（薄壳，逻辑在 micromani_hw.runtime）",
    license="Proprietary",
    entry_points={"console_scripts": ["mc600_node = micromani_drivers.mc600_node:main",
                                     "pgea_node = micromani_drivers.pgea_node:main",
                                     "safety_supervisor = micromani_drivers.safety_supervisor_node:main",
                                     "teleop_mapper = micromani_drivers.teleop_mapper_node:main",
                                     "pico_bridge = micromani_drivers.pico_bridge_node:main",
                                     "web_gateway = micromani_drivers.web_gateway_node:main",
                                     "force_sim = micromani_drivers.force_sim_node:main",
                                     "recorder = micromani_drivers.recorder_node:main",
                                     "camera_node = micromani_drivers.camera_node:main",
                                     "hkvl_node = micromani_drivers.hkvl_node:main"]},
)
