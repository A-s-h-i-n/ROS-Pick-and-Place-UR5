from setuptools import setup
import os
from glob import glob

package_name = 'vision_sorting_system'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/resource', ['resource/camera.sdf']),
        # Include all launch files.
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'resource'), glob('resource/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_detector = vision_sorting_system.camera_detector:main',
            'arm_controller = vision_sorting_system.arm_controller:main',
            'coordinator = vision_sorting_system.coordinator:main',
            'classifier_node = vision_sorting_system.classifier_node:main',
            'spawn_demo = vision_sorting_system.spawn_demo:main',
            'fake_gripper = vision_sorting_system.fake_gripper:main',
        ],
    },
)
