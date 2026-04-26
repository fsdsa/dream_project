from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'dream'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'msg'), glob('msg/*.msg')),
    (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),  # launch 파일 추가
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yubin',
    maintainer_email='yubin@todo.todo',
    description='CARLA ROS 2 navigation nodes for waypoint publishing, global routing, local planning, perception, and vehicle control.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
    'console_scripts': [
        'waypoint_publisher = dream.waypoint_publisher:main',
        'global_path_publisher = dream.global_path_publisher:main',
        'pure_pursuit = dream.pure_pursuit:main',
        'stanley = dream.stanley:main',
        'rviz = dream.showrviz:main',
        'open_global_path_publisher = dream.open_global_path:main',
        'open_pure_pursuit = dream.open_pure_pursuit:main',
        'rrt = dream.rrt:main',
        'makeobs = dream.makeobs:main',
        'objectdetect = dream.objectdetect:main',
        'localroute = dream.local_route:main',
        
    ],
    },
    package_data={
        'dream': ['*.csv'],
    },
    include_package_data=True,
)
