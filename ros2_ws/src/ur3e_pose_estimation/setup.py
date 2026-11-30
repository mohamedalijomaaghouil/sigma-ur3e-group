from glob import glob

from setuptools import find_packages, setup

package_name = 'ur3e_pose_estimation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='To be assigned',
    maintainer_email='todo@example.com',
    description='Target pose estimation for PBVS (Group B): ArUco IPPE_SQUARE/ITERATIVE, validity checks, desired pose',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_pose_estimator = ur3e_pose_estimation.nodes.aruco_pose_estimator:main',
            'pose_offline = ur3e_pose_estimation.scripts.pose_offline:main',
        ],
    },
)
