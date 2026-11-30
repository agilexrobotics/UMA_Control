from setuptools import find_packages, setup
import os
from glob import glob
package_name = 'agx_arm_ctrl'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # Keep legacy ROS scripts; the new visualization uses its console entry
        # point and normal Python-package installation, not a duplicate .py script.
        (os.path.join('lib', package_name), [
            path for path in glob('agx_arm_ctrl/*.py')
            if os.path.basename(path) != 'safety_visualization.py'
        ]),
    ],
    install_requires=[
        'setuptools',
        'numpy',
        'scipy',
        'casadi',
        'pin',
        'meshcat',
        'PyYAML',
    ],
    zip_safe=True,
    maintainer='AgileX Robotics',
    maintainer_email='agilex@agilex.ai',
    description='AgileX Robotic Arm ROS Package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'agx_arm_ctrl_single = agx_arm_ctrl.agx_arm_ctrl_single_node:main',
            'teleop_single_arm = agx_arm_ctrl.teleop_single_arm_node:main',
            'safety_visualization = agx_arm_ctrl.safety_visualization:main',
        ],
    },
)
