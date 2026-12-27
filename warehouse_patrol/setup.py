from glob import glob

from setuptools import find_packages, setup

package_name = 'warehouse_patrol'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/config', glob('config/*')),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/maps', glob('maps/*')),
        (f'share/{package_name}/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Afham Ahmed',
    maintainer_email='afham12ahmed@gmail.com',
    description='A simulated robot that patrols a warehouse with ROS 2 and Nav2.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'patrol = warehouse_patrol.patrol:main',
            'build_world = warehouse_patrol.build_world:main',
            'traffic = warehouse_patrol.traffic:main',
            'accidents = warehouse_patrol.accidents:main',
            'kidnap = warehouse_patrol.kidnap:main',
        ],
    },
)
