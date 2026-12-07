from glob import glob

from setuptools import setup

package_name = 'cutebot_irl'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='schindelux',
    maintainer_email='schindelux@todo.todo',
    description='Vrai robot Cutebot Pro : odometrie, moteurs, lidar, slam_toolbox',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            # nom de la commande = dossier.fichier:fonction
            'odom = cutebot_irl.odom_node:main',
            'lidar_read = cutebot_irl.LidarRead_Node:main',
        ],
    },
)
