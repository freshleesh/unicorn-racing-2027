from setuptools import find_packages, setup

package_name = 'unicorn_vehicle_params'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nhg0209',
    maintainer_email='nhgnhg250@gmail.com',
    description='Reader and checker of the vehicle parameter files',
    license='MIT',
    entry_points={'console_scripts': ['vehicle_params = unicorn_vehicle_params.cli:main']},
)
