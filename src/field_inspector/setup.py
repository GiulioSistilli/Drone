from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'field_inspector'

def package_files(directory):
    paths = []
    for (path, directories, filenames) in os.walk(directory):
        for filename in filenames:
            paths.append((os.path.join('share', package_name, path), [os.path.join(path, filename)]))
    return paths

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ] + package_files('models'),
    install_requires=['setuptools', 'mujoco'],
    zip_safe=True,
    maintainer='Author',
    maintainer_email='user@todo.todo',
    description='Drone autonomous 6-acre field inspector using MuJoCo.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mujoco_sim_node = field_inspector.mujoco_sim_node:main',
            'auto_inspector_node = field_inspector.auto_inspector_node:main'
        ],
    },
)
