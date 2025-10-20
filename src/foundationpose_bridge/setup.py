from setuptools import find_packages, setup
import os

package_name = 'foundationpose_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Explicitly install both launch files
        ('share/' + package_name + '/launch', [
            'launch/foundationpose_grasp.launch.py',
            'launch/join_camera_to_robot_launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='Bridge between FoundationPose and xArm for grasping.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'foundationpose_grasp_bridge = foundationpose_bridge.foundationpose_grasp_bridge:main'
        ],
    },
)
