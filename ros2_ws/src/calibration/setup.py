from setuptools import find_packages, setup

package_name = 'calibration'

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
    maintainer='Mohamed Ali JOMAA GHOUIL',
    maintainer_email='kamil.benmadi@sigma-clermont.fr',
    description='Camera intrinsic and Hand-Eye calibration benchmark (ROS 2 Jazzy).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'calibrate_intrinsics = calibration.calibrate_camera_intrinsics:main',
            'calibrate_hand_eye = calibration.calibrate_hand_eye:main',
        ],
    },
)
