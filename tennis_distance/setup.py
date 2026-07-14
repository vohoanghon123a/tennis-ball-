from setuptools import find_packages, setup

package_name = 'tennis_distance'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='honvo',
    maintainer_email='vohoanghon205@gmai.com',
    description='Tennis distance and map package',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'run_distance=tennis_distance.distance:main',
            'run_map=tennis_distance.map:main',
        ],
    },
)
