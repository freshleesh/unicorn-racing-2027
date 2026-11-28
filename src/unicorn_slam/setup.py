from glob import glob
from setuptools import setup

package_name = 'unicorn_slam'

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
    description='UNICORN mapping and localization launch/config',
    license='MIT',
    entry_points={
        'console_scripts': [
            'finish_map = unicorn_slam.finish_map:main',
            'set_initial_pose = unicorn_slam.set_initial_pose:main',
            'align_maps = unicorn_slam.align_maps:main',
            'carto_tf_bridge = unicorn_slam.carto_tf_bridge:main',
        ],
    },
)
