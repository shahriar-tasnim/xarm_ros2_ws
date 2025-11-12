from setuptools import setup
import os
from glob import glob

package_name = 'foundationpose_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install launch files (assuming in launch/ dir)
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cxt13',
    maintainer_email='your@email.com',
    description='Bridge for FoundationPose with xArm grasping',
    license='BSD',  # Or your license
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fp_publish_detObjects_to_base_rpy = foundationpose_bridge.fp_publish_detObjects_to_base_rpy:main',
            'fp_grasp_xarm_api = foundationpose_bridge.fp_grasp_xarm_api:main',
        ],
    },
)