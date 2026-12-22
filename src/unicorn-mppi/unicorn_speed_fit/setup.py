from setuptools import find_packages, setup

package_name = 'unicorn_speed_fit'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/speed_fit.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nhg0209',
    maintainer_email='nhgnhg250@gmail.com',
    description='Online acceleration limits and speed profiles fitted to them',
    license='MIT',
    entry_points={'console_scripts': ['speed_fit = unicorn_speed_fit.speed_fit_node:main']},
)
