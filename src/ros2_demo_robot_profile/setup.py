from glob import glob

from setuptools import find_packages, setup

package_name = 'ros2_demo_robot_profile'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/sites', glob('config/sites/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='marcuswang',
    maintainer_email='976587939@qq.com',
    description='机器人与场地配置抽象（RobotProfile / SiteConfig）',
    license='Apache-2.0',
    tests_require=['pytest'],
)
