from glob import glob
from setuptools import find_packages, setup

package_name = 'tuah_patrol'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),

        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='alfhaqem',
    maintainer_email='FB23007@adab.umpsa.edu.my',
    description='Drives TUAH around its checkpoints, stops for obstacles, and logs photos and alerts.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'patrol = tuah_patrol.patrol:main',
            'patrol_logger = tuah_patrol.patrol_logger:main',
            'route_markers = tuah_patrol.route_markers:main',
            'patrol_alerts = tuah_patrol.patrol_alerts:main',
            'random_people = tuah_patrol.random_people:main',
            'dashboard = tuah_patrol.dashboard:main',
            'people_detector = tuah_patrol.people_detector:main',
        ],
    },
)
