from glob import glob
from setuptools import setup

package_name = 'unicorn_rl'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nuc4',
    maintainer_email='nuc4@todo.todo',
    description='Residual-RL racing policy as a controller',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rl_node = unicorn_rl.rl_node:main',
            'global_waypoints = unicorn_rl.global_waypoints:main',
        ],
    },
)
