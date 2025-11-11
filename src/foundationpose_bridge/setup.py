from setuptools import setup

package_name = 'foundationpose_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cxt13',  # Replace with your name
    maintainer_email='your_email@example.com',  # Replace with your email
    description='FoundationPose bridge for xArm in ROS2',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fp_publish_detObjects_to_base_rpy = foundationpose_bridge.fp_publish_detObjects_to_base_rpy:main',
            'fp_grasp_xarm_api = foundationpose_bridge.fp_grasp_xarm_api:main',
        ],
    },
)