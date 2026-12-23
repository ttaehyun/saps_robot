import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'saps_arm_gui'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='saps',
    maintainer_email='rth0824@naver.com',
    description='PyQt5 Control, Verification, Telemetry, and Plug-and-Play Node Manager GUI for SAPS 6-DOF Arm',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_gui = saps_arm_gui.main_window:main',
        ],
    },
)
