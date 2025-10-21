from setuptools import setup

package_name = 'robot2_imu_serial'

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
    maintainer='Your Name',
    maintainer_email='your_email@example.com',
    description='Simple velocity control node',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_serial_node = robot2_imu_serial.imu_serial_node:main',
            'imu_yaw_serial_node = robot2_imu_serial.imu_yaw_serial_node:main',
            'velocity_control_node = robot2_imu_serial.velocity_control_node:main',
            'simple_velocity_node = robot2_imu_serial.simple_velocity_node:main',
            'scaled_velocity_node = robot2_imu_serial.scaled_velocity_node:main',
            'hybrid_velocity_node = robot2_imu_serial.hybrid_velocity_node:main',
        ],
    },
)
