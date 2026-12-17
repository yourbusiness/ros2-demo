from glob import glob

from setuptools import find_packages, setup

package_name = 'ros2_demo_patrol'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='marcuswang',
    maintainer_email='976587939@qq.com',
    description='关卡 11：多点巡检客户端（Nav2 ActionClient 业务示例）',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol_client = ros2_demo_patrol.patrol_client:main',
            'patrol_through_poses = '
            'ros2_demo_patrol.patrol_through_poses:main',
        ],
    },
)
