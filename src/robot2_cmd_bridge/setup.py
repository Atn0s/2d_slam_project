from setuptools import setup

package_name = 'robot2_cmd_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    author='you',
    author_email='you@example.com',
    description='Bridge /cmd_vel to discrete base commands (F/B/L/R/S)',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'cmd_bridge_node = robot2_cmd_bridge.cmd_bridge_node:main',
        ],
    },
)
