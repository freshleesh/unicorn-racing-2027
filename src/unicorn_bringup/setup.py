from glob import glob
from setuptools import setup

package_name = 'unicorn_bringup'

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
    description='UNICORN low-level bringup',
    license='MIT',
    entry_points={
        'console_scripts': [
            'cmd_gate = unicorn_bringup.cmd_gate:main',
            'unicorn_manager = unicorn_bringup.unicorn_manager:main',
        ],
    },
)
