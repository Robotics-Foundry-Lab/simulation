from setuptools import find_packages, setup

package_name = 'ddsm210_emulator'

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
    description='Emulates the serial bus with the four DDSM210 motors for the real motor_control node',
    license='Apache-2.0',
    entry_points={'console_scripts': ['ddsm210_emulator = ddsm210_emulator.node:main']},
)
