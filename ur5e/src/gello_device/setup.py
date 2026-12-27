from setuptools import find_packages, setup
import glob

package_name = 'gello_device'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ("share/" + package_name + "/config", glob.glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob.glob("launch/*.launch.py"))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='GELLO maintainers',
    maintainer_email='maintainer@example.org',
    description='GELLO joint publisher for UR5e',
    license='LicenseRef-Unspecified',
    entry_points={
        'console_scripts': [
            'gello_node = gello_device.gello_node:main'
        ],
    },
)
