from setuptools import find_packages, setup

package_name = 'tracker_pkg'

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
    maintainer='Chris Lomeli',
    maintainer_email='chrisjlomeli@gmail.com',
    description='Turtle-hunting hunter node: drives a turtlesim turtle to chase and catch the nearest target, nearest-first.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hunter = tracker_pkg.ros.main:main',
        ],
    },
)
