# 安装 usv_ccs_bridge：打包 CCS 平台适配节点和假平台，并注册 ament 资源索引、启动文件与配置。
from glob import glob
from setuptools import setup

setup(
    name='usv_ccs_bridge', version='0.1.0', packages=['usv_ccs_bridge', 'usv_ccs_bridge.ccs_controller',
                                                        'usv_ccs_bridge.ccs_controller_1104'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/usv_ccs_bridge']),
                ('share/usv_ccs_bridge', ['package.xml']),
                ('share/usv_ccs_bridge/launch', glob('launch/*.launch.py')),
                ('share/usv_ccs_bridge/config', glob('config/*'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Winter', maintainer_email='913982779@qq.com', license='BSD',
    description='Adapter between the CCS test platform and the navigation stack',
    # console_scripts 将 ROS 可执行入口映射到适配节点和假平台的 main 函数。
    entry_points={'console_scripts': ['ccs_bridge_node = usv_ccs_bridge.bridge_node:main',
                                      'fake_ccs_server = usv_ccs_bridge.fake_server:main']},
)
