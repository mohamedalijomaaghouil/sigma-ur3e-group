from glob import glob

from setuptools import find_packages, setup

package_name = 'ur3e_pbvs'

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
    description='PBVS (Group B): imported object servo controller (B5) with corrections, perception adapter, '
                'synthetic closed-loop study and live dry run (no robot command)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pbvs_dry_run = ur3e_pbvs.nodes.pbvs_dry_run:main',
            'pbvs_sim = ur3e_pbvs.scripts.pbvs_sim:main',
            'pbvs_servo = ur3e_pbvs.nodes.pbvs_servo:main',
            'pbvs_monitor = ur3e_pbvs.nodes.pbvs_monitor:main',
        ],
    },
)
