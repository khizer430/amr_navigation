import os
from glob import glob
from setuptools import setup

package_name = 'amr_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Khizer Kashif',
    maintainer_email='user@todo.todo',
    description='Autonomous Mobile Robot Navigation with EKF and Reactive Avoidance',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'a_star_planner = amr_navigation.a_star_planner:main',
            'pure_pursuit = amr_navigation.pure_pursuit:main',
            'dynamic_avoidance = amr_navigation.dynamic_avoidance:main',
        ],
    },
)