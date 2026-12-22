
import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ld14_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # C\u00e0i \u0111\u1eb7t th\u01b0 m\u1ee5c launch, rviz v\u00e0 urdf
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'),
            glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robotlidar',
    maintainer_email='robotlidar@todo.todo',
    description='LD14 LiDAR Driver',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ld14_node = ld14_driver.ld14_node:main',
            'cmd_vel_bridge = ld14_driver.cmd_vel_bridge:main',
            'obstacle_avoidance = ld14_driver.obstacle_avoidance:main',
        ],
    },
)

