from glob import glob

from setuptools import find_packages, setup

package_name = 'robotis_rokoko'
setup(
    name=package_name,
    version='1.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/models', glob('models/*.npz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    author='Dayeon Woo',
    maintainer='Pyo',
    maintainer_email='pyo@robotis.com',
    description='Arm teleoperation with Rokoko gloves',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rokoko_teleop = robotis_rokoko.rokoko_teleop:main',
        ],
    },
)
