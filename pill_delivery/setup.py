from glob import glob

from setuptools import setup

package_name = 'pill_delivery'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/markers', glob('markers/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pill_delivery',
    maintainer_email='user@example.com',
    description='Pick a pill bottle by ArUco marker and hand it to a person (TurtleBot3 + OpenMANIPULATOR-X).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception = pill_delivery.perception_node:main',
            'mission = pill_delivery.mission_node:main',
            'camera_tf = pill_delivery.camera_tf:main',
            'tool = pill_delivery.tools:main',
        ],
    },
)
