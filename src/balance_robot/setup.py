import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'balance_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch File 설치
        (os.path.join('share', package_name, 'launch'),
        glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'imu_node = balance_robot.imu_node:main',
            'calibration_node = balance_robot.calibration_node:main',
            'balance_node = balance_robot.balance_node:main',
            'balance_fast_node = balance_robot.balance_fast_node:main',
            'pid_node = balance_robot.pid_node:main',
            'motor_node = balance_robot.motor_node:main',
        ],
    },
)
