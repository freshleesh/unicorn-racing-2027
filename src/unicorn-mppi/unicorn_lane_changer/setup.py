from setuptools import find_packages, setup

package_name = 'unicorn_lane_changer'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/lane_changer.launch.py', 'launch/lane_ff.launch.py', 'launch/racestack.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nhg0209',
    maintainer_email='nhgnhg250@gmail.com',
    description='Parallel lanes around the global raceline and the state machine that changes between them',
    license='MIT',
    entry_points={'console_scripts': [
        'make_lanes = unicorn_lane_changer.make_lanes:main',
        'lane_changer = unicorn_lane_changer.lane_changer_node:main',
        'ff_lane_controller = unicorn_lane_changer.ff_lane_node:main',
        'lane_keyboard = unicorn_lane_changer.lane_keyboard:main',
    ]},
)
