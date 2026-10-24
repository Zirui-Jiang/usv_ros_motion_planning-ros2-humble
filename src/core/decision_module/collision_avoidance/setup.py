# 安装 collision_avoidance：打包动态目标避碰的纯算法（目标预测、会遇判定、候选机动推演与代价），并注册 ament 资源索引和包元数据。
from setuptools import find_packages, setup

package_name = "collision_avoidance"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test", "tests")),
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"])],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="winter",
    maintainer_email="913982779@qq.com",
    description="Pure Python dynamic-target collision avoidance with COLREGs-aware maneuver selection",
    license="GPL-3.0-only",
    extras_require={"test": ["pytest"]},
)
