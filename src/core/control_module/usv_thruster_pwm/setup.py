# 安装 usv_thruster_pwm：打包 PCA9685 电调输出节点、启动文件与默认参数，并注册 ament 资源索引。
from glob import glob
from setuptools import setup

setup(
    name='usv_thruster_pwm', version='0.1.0', packages=['usv_thruster_pwm'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/usv_thruster_pwm']),
                ('share/usv_thruster_pwm', ['package.xml', 'README.md']),
                ('share/usv_thruster_pwm/launch', glob('launch/*.launch.py')),
                ('share/usv_thruster_pwm/config', glob('config/*.yaml'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Winter', maintainer_email='913982779@qq.com', license='BSD',
    description='Forward normalized thruster commands to ESCs through a PCA9685',
    # console_scripts 将 ROS 可执行入口映射到节点模块的 main 函数。
    entry_points={'console_scripts': ['thruster_pwm_node = usv_thruster_pwm.node:main']},
)
