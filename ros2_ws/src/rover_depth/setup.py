from glob import glob
from setuptools import setup

package_name = 'rover_depth'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nehith',
    maintainer_email='vemulapallinehith@gmail.com',
    description='Depth from the ordinary camera, scaled by the floor',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'depth_eval = rover_depth.depth_eval:main',
        ],
    },
)
