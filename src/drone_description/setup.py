import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'drone_description'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # --- Package files ---
        # Colcon collects them into share
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vaios',
    maintainer_email='vaios@todo.com',
    description='Drone Swarm Simulation Package',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'auto_pilot = drone_description.auto_pilot:main',
            'city_traffic = drone_description.city_traffic:main',
            'decision_maker = drone_description.decision_maker:main',
            'drone2_perception = drone_description.drone2_perception:main',
            'drone2_vanguard = drone_description.drone2_vanguard:main',
            'drone_perception = drone_description.drone_perception:main',
            'drone_perception_old = drone_description.drone_perception_old:main',
        ],
    },
)
