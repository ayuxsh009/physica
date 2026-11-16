from setuptools import find_packages, setup

package_name = 'physica_autonomy'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Physica maintainers',
    maintainer_email='maintainer@example.com',
    description='Autonomy: FSM, A* planning on occupancy grids, missions, target following, recovery.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['autonomy_node = physica_autonomy.autonomy_node:main']},
)
