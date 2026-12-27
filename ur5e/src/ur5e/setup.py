from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ur5e'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='GELLO maintainers',
    maintainer_email='maintainer@example.org',
    description='ROS 2 controller for UR5e arms',
    license='LicenseRef-Unspecified',
    entry_points={
        'console_scripts': [
            'ur5e_node = ur5e.ur5e_node:main',
        ],
    },
)
