from setuptools import setup
import os
from glob import glob

package_name = 'goal_oriented_explorer'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your_email@example.com',
    description='Goal-oriented exploration for maze solving',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'explorer_node = goal_oriented_explorer.explorer_node:main',
            'waypoint_navigator = goal_oriented_explorer.waypoint_navigator:main',
        ],
    },
)
