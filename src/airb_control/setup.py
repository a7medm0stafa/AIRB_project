from glob import glob

from setuptools import find_packages, setup

package_name = 'airb_control'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AIRB course',
    maintainer_email='airb@example.com',
    description='Teleoperation, navigation and manipulator nodes for the AIRB robot',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'teleop = airb_control.teleop:main',
            'manipulator = airb_control.manipulator:main',
            'navigator = airb_control.navigation:navigator_main',
            'go_to = airb_control.navigation:go_to_main',
        ],
    },
)
