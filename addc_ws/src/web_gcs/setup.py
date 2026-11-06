import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'web_gcs'
setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'www'), glob('www/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aj',
    maintainer_email='aj@todo.todo',
    description='web_gcs',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
