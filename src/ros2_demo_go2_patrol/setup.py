from glob import glob

from setuptools import find_packages, setup

package_name = 'ros2_demo_go2_patrol'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/scripts', glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='marcuswang',
    maintainer_email='976587939@qq.com',
    description='Go2 20 m × 15 m 厂房自动巡检专用包',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'go2_patrol_client = ros2_demo_go2_patrol.patrol_client:main',
            'go2_patrol_preflight = ros2_demo_go2_patrol.patrol_preflight:main',
            'go2_patrol_monitor = ros2_demo_go2_patrol.patrol_monitor:main',
            'go2_patrol_config_summary = ros2_demo_go2_patrol.config_summary:main',
        ],
    },
)
