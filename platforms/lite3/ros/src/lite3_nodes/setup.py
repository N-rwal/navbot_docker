from setuptools import find_packages, setup

package_name = 'lite3_nodes'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vrtb',
    maintainer_email='vrtb@example.com',
    description='Deeplab Lite3 helper nodes',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'heartbeat = lite3_nodes.heartbeat:main',
            'nav_mode = lite3_nodes.nav_mode:main',
        ],
    },
)
