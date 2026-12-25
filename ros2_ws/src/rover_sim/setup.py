from glob import glob
from setuptools import setup

package_name = 'rover_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/worlds/textures', glob('worlds/textures/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nehith',
    maintainer_email='vemulapallinehith@gmail.com',
    description='Gazebo Fortress simulation of the SLAM rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_sensors = rover_sim.sim_sensors_node:main',
            'drive_check = rover_sim.drive_check:main',
        ],
    },
)
