from glob import glob

from setuptools import find_packages, setup

package_name = 'physica_simulation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Physica maintainers',
    maintainer_email='maintainer@example.com',
    description='Gazebo Harmonic worlds, bridge config, maps and simulation launch for Physica.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'generate_map = physica_simulation.generate_map:main',
    ]},
)
