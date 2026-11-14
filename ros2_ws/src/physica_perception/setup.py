from glob import glob

from setuptools import find_packages, setup

package_name = 'physica_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', glob('models/*.onnx')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Physica maintainers',
    maintainer_email='maintainer@example.com',
    description='Camera and LiDAR perception: colour CV, YOLOX-Nano ONNX, tracking, obstacle sectors.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'perception_node = physica_perception.perception_node:main',
        'lidar_node = physica_perception.lidar_node:main',
    ]},
)
