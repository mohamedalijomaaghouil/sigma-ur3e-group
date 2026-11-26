from glob import glob

from setuptools import find_packages, setup

package_name = 'ur3e_calibration'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='To be assigned',
    maintainer_email='todo@example.com',
    description='Camera, hand-eye and TCP calibration',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'flange_pose_recorder = ur3e_calibration.nodes.flange_pose_recorder:main',
            'estimate_tcp = ur3e_calibration.scripts.estimate_tcp:main',
            'check_controller_fk = ur3e_calibration.scripts.estimate_tcp:main_check',
        ],
    },
)
