from glob import glob

from setuptools import find_packages, setup

package_name = 'palm_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jiani Zhang',
    maintainer_email='jiani.zhang@students.iaac.net',
    description='Hand-gesture teleoperation of a UR robot via MoveIt Servo',
    license='MIT',
    entry_points={
        'console_scripts': [
            'palm_teleop_node = palm_teleop.palm_teleop_node:main',
        ],
    },
)
