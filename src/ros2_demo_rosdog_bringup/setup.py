from glob import glob

from setuptools import find_packages, setup

package_name = 'ros2_demo_rosdog_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config',
            glob('config/*.yaml') + glob('config/*.env') + glob('config/*.template')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='marcuswang',
    maintainer_email='976587939@qq.com',
    description='ROSDog 实机 bringup 模板与配置（预留）',
    license='Apache-2.0',
    tests_require=['pytest'],
)
