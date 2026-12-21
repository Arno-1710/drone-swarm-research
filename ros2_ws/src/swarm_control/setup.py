import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'swarm_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='Swarm-level nodes for namespaced multi-UAV ROS 2.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'swarm_manager = swarm_control.swarm_manager:main',
            'network_monitor = swarm_control.network_monitor:main',
            'exploration_map = swarm_control.exploration_map:main',
            'experiment_logger = swarm_control.experiment_logger:main',
            'policy_runner = swarm_control.policy_runner:main',
            'resilient_nav = swarm_control.resilient_nav:main',
        ],
    },
)
