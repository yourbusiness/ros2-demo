from glob import glob

from setuptools import find_packages, setup

package_name = 'pkg_demo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            glob('launch/*.launch.py')),
        ('share/' + package_name + '/config',
            glob('config/*.yaml')),
        ('share/' + package_name + '/urdf',
            glob('urdf/*.urdf') + glob('urdf/*.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='marcuswang',
    maintainer_email='976587939@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
          'node_demo = pkg_demo.node_demo:main',
          'pubsub = pkg_demo.pubsub:main',
          'service_demo = pkg_demo.service_demo:main',
          'service_client = pkg_demo.service_client:main',
          'action_demo = pkg_demo.action_demo:main',
          'action_client = pkg_demo.action_client:main',
          'param_node = pkg_demo.param_node:main',
          'tf_broadcaster = pkg_demo.tf_broadcaster:main',
          'tf_listener = pkg_demo.tf_listener:main',
          'turtle_auto = pkg_demo.turtle_auto:main',
          'turtle_square = pkg_demo.turtle_square:main'
        ],
    },
)
