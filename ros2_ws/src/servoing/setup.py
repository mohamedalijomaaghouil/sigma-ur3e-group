from setuptools import find_packages, setup

package_name = 'servoing'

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
    description='UR3e MoveIt 2 control, 100 Hz IBVS/PBVS/2.5D visual servoing, and Look-Mark-Latch FSM (ROS 2 Jazzy).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'cartesian_moveit = servoing.ur3e_cartesian_moveit:main',
            'benchmark_step4 = servoing.benchmark_step4_servo:main',
        ],
    },
)
