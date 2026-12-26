from setuptools import find_packages, setup

package_name = 'wheel_bridge'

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
    maintainer='Robotics Foundry Lab',
    maintainer_email='noreply@example.com',
    description='Simple replacement of motor_control: cmd_vel_mux to wheel speeds, wheel speeds to odometry',
    license='Apache-2.0',
    entry_points={'console_scripts': ['wheel_bridge = wheel_bridge.node:main']},
)
