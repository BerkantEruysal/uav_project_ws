from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'hunt_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Config dosyalarını yükle
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Berkant',
    maintainer_email='berkant@todo.com',
    description='Av (hedef) İHA kontrolü — Offboard modda otonom uçuş desenleri',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hunt_node = hunt_controller.hunt_node:main',
            'radar_simulator = hunt_controller.radar_simulator:main',
        ],
    },
)
