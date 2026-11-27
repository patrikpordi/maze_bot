import os
from glob import glob

from setuptools import setup

package_name = 'maze_bot'


def tree(src):
    """Install a directory tree (e.g. models/) keeping its structure."""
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
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ] + tree('models'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Patrik Dominik Pördi',
    maintainer_email='pad@mmmi.sdu.dk',
    description='Gazebo maze teaching package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'wall_follower = maze_bot.wall_follower:main',
            'aruco_tf = maze_bot.aruco_tf:main',
            'tf_matrix = maze_bot.tf_matrix:main',
            'nav_to_exit = maze_bot.nav_to_exit:main',
        ],
    },
)
