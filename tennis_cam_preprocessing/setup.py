from setuptools import find_packages, setup

package_name = 'tennis_cam_preprocessing'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='honvo',
    maintainer_email='vohoanghon205@gmail.com',
    description='Camera preprocessing node for the tennis-ball pipeline.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'run_cam = tennis_cam_preprocessing.cam_node:main',
        ],
    },
)
