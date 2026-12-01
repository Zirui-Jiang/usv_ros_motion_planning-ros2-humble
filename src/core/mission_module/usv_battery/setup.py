# 安装 usv_battery：打包电量监控与低电量返航节点、启动文件与默认参数，并注册 ament 资源索引。
from glob import glob
from setuptools import setup

setup(
    name='usv_battery', version='0.1.0', packages=['usv_battery'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/usv_battery']),
                ('share/usv_battery', ['package.xml', 'README.md']),
                ('share/usv_battery/launch', glob('launch/*.launch.py')),
                ('share/usv_battery/config', glob('config/*.yaml'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Winter', maintainer_email='913982779@qq.com', license='BSD',
    description='Battery monitor with low battery return-to-home for the lab boat',
    # console_scripts 将 ROS 可执行入口映射到节点模块的 main 函数。
    entry_points={'console_scripts': ['battery_node = usv_battery.node:main']},
)
