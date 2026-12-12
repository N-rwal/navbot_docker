from setuptools import setup

package_name = 'drone_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='N-rwal',
    maintainer_email='n-rwal@users.noreply.github.com',
    description='DDS bridges for the ArduPilot drone (velocity, IMU, external nav)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dds_bridge = drone_bridge.dds_bridge:main',
            'imu_bridge = drone_bridge.imu_bridge:main',
            'vision_bridge = drone_bridge.vision_bridge:main',
        ],
    },
)
