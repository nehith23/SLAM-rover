from glob import glob
from setuptools import setup

package_name = 'rover_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nehith',
    maintainer_email='vemulapallinehith@gmail.com',
    description='Wheel plus gyro odometry for the SLAM rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wheel_odometry = rover_localization.wheel_odometry_node:main',
            'gyro_bias = rover_localization.gyro_bias_node:main',
            'square_test = rover_localization.square_test:main',
        ],
    },
)
