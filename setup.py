import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'vrx_odev'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='VRX WAM-V odev paketi',
    license='MIT',
    entry_points={
        'console_scripts': [
            'yon_pid = vrx_odev.yon_pid:main',
            'hedef_pid = vrx_odev.hedef_pid:main',
        ],
    },
)
