from setuptools import find_packages, setup

package_name = 'ur3e_control'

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
    maintainer='To be assigned',
    maintainer_email='todo@example.com',
    description='UR3e kinematics (FK, geometric and camera Jacobians) imported from the B2 suite; explicit calibration loading',
    license='TODO',
    tests_require=['pytest'],
)
