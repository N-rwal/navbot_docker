from setuptools import setup

package_name = 'navbot_goal_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vrtb',
    maintainer_email='vrtb@example.com',
    description='Bridge standard /goal_pose to nav2 NavigateToPose',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'goal_bridge = navbot_goal_bridge.goal_bridge:main',
        ],
    },
)
