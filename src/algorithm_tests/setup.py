from setuptools import find_packages, setup

package_name = 'algorithm_tests'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='arwen',
    maintainer_email='75691062+BerkantEruysal@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'kalman_test_node = algorithm_tests.kalman_test_node:main',
            'extended_kalman_test_node = algorithm_tests.extended_kalman_test_node:main'
        ],
    },
)
