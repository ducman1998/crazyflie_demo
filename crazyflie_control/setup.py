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
        'body_rate_hover_simple = crazyflie_control.body_rate_hover_simple:main',
        'body_rate_circle_demo = crazyflie_control.body_rate_circle_demo:main',
        'state_estimate_monitor = crazyflie_control.state_estimate:main',
        'connection_benchmark = crazyflie_control.connection_benchmark:main',
        'takeoff_hover_land = crazyflie_control.takeoff_hover_land:main',
        'swarm_takeoff_land = crazyflie_control.swarm_takeoff_land:main',
        'swarm_rotate_land = crazyflie_control.swarm_rotate_land:main',
        'swarm_visualization = crazyflie_control.swarm_visualization:main',
        'move_in_pattern = crazyflie_control.move_in_pattern:main',
        'vel_cmd_demo = crazyflie_control.vel_cmd_demo:main',
        'cbf = crazyflie_control.cbf:main',
    ]},
)
