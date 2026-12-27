from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'websocket_client'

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
    description='WebSocket policy client for dual UR5e arms',
    license='LicenseRef-Unspecified',
    entry_points={
        'console_scripts': [
            'websocket_client_node = websocket_client.websocket_client_node:main',
        ],
    },
)
