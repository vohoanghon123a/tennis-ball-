from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'tennis_navigation'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='honvo',
    maintainer_email='vohoanghon205@gmail.com',
    description='Batch TSP zigzag navigation for tennis-ball collection.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'run_grid_navigation = tennis_navigation.grid_navigation_node:main',
            'run_navigation_map = tennis_navigation.navigation_map_node:main',
            'run_ball_collector = tennis_navigation.ball_collector_node:main',
        ],
    },
)
