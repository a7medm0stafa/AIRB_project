from pathlib import Path

from setuptools import find_packages, setup

package_name = 'airb_simulation'


def data_files():
    """Install launch/, config/, worlds/, maps/ and models/ (recursively) into share/."""
    files = [('share/ament_index/resource_index/packages', ['resource/' + package_name]),
             ('share/' + package_name, ['package.xml'])]
    for top in ('launch', 'config', 'worlds', 'maps', 'models'):
        for folder in [Path(top), *Path(top).rglob('*')]:
            if folder.is_dir():
                contents = sorted(str(f) for f in folder.iterdir() if f.is_file())
                if contents:
                    files.append((f'share/{package_name}/{folder}', contents))
    return files


setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    data_files=data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AIRB course',
    maintainer_email='airb@example.com',
    description='TurtleBot3 + OpenMANIPULATOR-X in the course house, Nav2, sensor noise',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'noisy_odometry = airb_simulation.noisy_odometry:main',
            'noisy_imu = airb_simulation.noisy_imu:main',
            'localization_error = airb_simulation.localization_error:main',
        ],
    },
)
