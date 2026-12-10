import os
from glob import glob
from setuptools import setup

package_name = 'line_follower_sim'


def tree(src):
    """Kumpulkan semua file di folder (rekursif) untuk data_files."""
    out = []
    for root, _, files in os.walk(src):
        if files:
            out.append((os.path.join('share', package_name, root),
                        [os.path.join(root, f) for f in files]))
    return out


setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/meshes', glob('meshes/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ] + tree('models'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='refan',
    maintainer_email='refan@todo.todo',
    description='Simulasi robot line follower dengan ROS 2 Humble + Gazebo Fortress',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ir_sensor_array = line_follower_sim.ir_sensor_node:main',
            'line_follower = line_follower_sim.line_follower_node:main',
        ],
    },
)
