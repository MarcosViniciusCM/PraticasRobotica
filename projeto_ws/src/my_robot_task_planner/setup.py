from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'my_robot_task_planner'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Equipe Robotica',
    maintainer_email='andrexwo@ufpb.br',
    description='Planejamento de tarefas com Arvore de Comportamentos para o warehouse_task_challenge.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_bt_node = my_robot_task_planner.mission_bt_node:main',
        ],
    },
)
