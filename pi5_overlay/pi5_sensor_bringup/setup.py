from setuptools import find_packages, setup

package_name = 'pi5_sensor_bringup'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/sensors.launch.py']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='pi5',
    maintainer_email='pi5@localhost',
    description='Bringup package for the Pi 5 sensor stack.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'depth_obstacle_cloud = pi5_sensor_bringup.depth_obstacle_cloud:main',
            'person_follow_controller = pi5_sensor_bringup.person_follow_controller:main',
        ],
    },
)
