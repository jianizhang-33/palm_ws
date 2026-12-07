from setuptools import find_packages, setup

package_name = 'palm_detector'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jiani Zhang',
    maintainer_email='jiani.zhang@students.iaac.net',
    description='Open palm / fist detection from a webcam stream',
    license='MIT',
    entry_points={
        'console_scripts': [
            'palm_detector_node = palm_detector.palm_detector_node:main',
        ],
    },
)
