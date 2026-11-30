from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'qupa_desktop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.rviz') + glob('config/*.yaml')
            + glob('config/*.template')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Torres',
    maintainer_email='todo@todo.com',
    description='PC-side launch files and RViz configurations for QUPA robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'calibrate_mask  = qupa_desktop.calibrate_mask:main',
            'calibrate_range = qupa_desktop.calibrate_range:main',
            'target_ranger   = qupa_desktop.target_ranger_node:main',
            'shape_observer  = qupa_desktop.shape_observer_node:main',
            'target_logger   = qupa_desktop.target_logger_node:main',
            'plot_targets    = qupa_desktop.plot_targets:main',
            'bag_to_targets  = qupa_desktop.bag_to_targets:main',
        ],
    },
)
