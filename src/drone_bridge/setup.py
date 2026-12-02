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
    description='MAVROS bridge nodes for the drone',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mavros_bridge = drone_bridge.mavros_bridge:main',
            'stream_rates = drone_bridge.stream_rates:main',
            'vision_bridge = drone_bridge.vision_bridge:main',
        ],
    },
)
