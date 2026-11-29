import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'saps_arm_can'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='a',
    maintainer_email='rth0824@naver.com',
    description='6-DOF Robotic Arm CAN Bus Control Package for MKS SERVO42D/57D',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mks_can_bridge_node = saps_arm_can.mks_can_bridge_node:main',
            'test_arm_move = saps_arm_can.test_arm_move:main',
        ],
    },
)
