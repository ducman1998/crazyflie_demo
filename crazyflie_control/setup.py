from glob import glob
from setuptools import find_packages, setup

setup(
    name='crazyflie_control',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/crazyflie_control']),
        ('share/crazyflie_control', ['package.xml', 'README.md', 'LICENSE']),
        ('share/crazyflie_control/launch', glob('launch/*.launch.py')),
        ('share/crazyflie_control/config', glob('config/*.yaml')),
        ('share/crazyflie_control/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='johnvo',
    maintainer_email='ducman1998@gmail.com',
    description='Crazyflie offboard body-rate and thrust control for ROS 2.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'generate_trajectory = crazyflie_control.generate_trajectory:main',
        'swarm_high_level_control = crazyflie_control.swarm_high_level_control:main',
        'state_estimate_monitor = crazyflie_control.state_estimate_monitor:main',
        'connection_benchmark = crazyflie_control.connection_benchmark:main',
        'swarm_takeoff_hover_land = crazyflie_control.swarm_takeoff_hover_land:main',
        'swarm_velocity_control = crazyflie_control.swarm_velocity_control:main',
        'swarm_body_rate_thrust_control = crazyflie_control.swarm_body_rate_thrust_control:main',
        'swarm_cbf_velocity_control = crazyflie_control.swarm_cbf_velocity_control:main',
        'swarm_visualization = crazyflie_control.swarm_visualization:main',
    ]},
)
