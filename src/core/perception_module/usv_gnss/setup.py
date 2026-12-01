# 安装 usv_gnss：打包 GNSS 串口定位节点、启动文件与默认参数，并注册 ament 资源索引。
from glob import glob
from setuptools import setup

setup(
    name='usv_gnss', version='0.1.0', packages=['usv_gnss'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/usv_gnss']),
                ('share/usv_gnss', ['package.xml', 'README.md']),
                ('share/usv_gnss/launch', glob('launch/*.launch.py')),
                ('share/usv_gnss/config', glob('config/*.yaml'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Winter', maintainer_email='913982779@qq.com', license='BSD',
    description='Odometry and TF from a dual-antenna GNSS receiver (NMEA RMC + GPTRA over serial)',
    # console_scripts 将 ROS 可执行入口映射到节点模块的 main 函数。
    entry_points={'console_scripts': ['gnss_odometry_node = usv_gnss.node:main']},
)
