from glob import glob

from setuptools import find_packages, setup

package_name = 'ur3e_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/cap_profiles', glob('config/cap_profiles/*.yaml')),
        ('share/' + package_name + '/config/cap_geometry', glob('config/cap_geometry/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='To be assigned',
    maintainer_email='todo@example.com',
    description='Shared perception: detection and 2D features (ArUco first; classical and DL later)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_detector = ur3e_perception.nodes.aruco_detector:main',
            'aruco_offline = ur3e_perception.scripts.aruco_offline:main',
            'hsv_tuner = ur3e_perception.nodes.hsv_tuner:main',
            'cap_viewer = ur3e_perception.nodes.cap_viewer:main',
            'cap_eval = ur3e_perception.scripts.cap_eval:main',
            'rim_annotator = ur3e_perception.scripts.rim_annotator:main',
        ],
    },
)
