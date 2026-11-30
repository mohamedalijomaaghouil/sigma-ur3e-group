from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'ur3e_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), [f for f in glob('config/*') if os.path.isfile(f)]),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kamil BENMADI',
    maintainer_email='kamil.benmadi@sigma-clermont.fr',
    description='UR3e workcell bringup, Hand-Eye TF, config, and OnRobot 2FG7 XML-RPC driver (ROS 2 Jazzy).',
    license='MIT',
)
