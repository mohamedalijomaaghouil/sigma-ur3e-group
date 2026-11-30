from setuptools import find_packages, setup

package_name = 'perception'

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
    maintainer='Kevin PALAIO CORREIA',
    maintainer_email='kamil.benmadi@sigma-clermont.fr',
    description='RGB-only ArUco, OpenCV, SfM, and YOLOv8 perception (ROS 2 Jazzy).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sfm_pose = perception.sfm_pose_estimator:main',
            'grasp_detector = perception.grasp_detector:main',
        ],
    },
)
