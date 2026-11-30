from setuptools import find_packages, setup

package_name = 'ur3e_velocity'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kamil BENMADI',
    maintainer_email='kamil.benmadi@sigma-clermont.fr',
    description='UR3e calibrated kinematics and 100 Hz ROS 2 velocity bridge (ROS 2 Jazzy).',
    license='MIT',
)
