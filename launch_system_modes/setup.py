from setuptools import find_packages
from setuptools import setup

package_name = 'launch_system_modes'

setup(
    name=package_name,
    version='0.7.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'launch_ros',
        'lifecycle_msgs',
        'setuptools',
        'system_modes_msgs',
        ],
    zip_safe=True,
    maintainer='Unmaintained see http://wiki.ros.org/MaintenanceGuide#Claiming_Maintainership',
    maintainer_email='ros-orphaned-packages@googlegroups.com',
    keywords=['ROS', 'launch', 'system modes'],
    description='System modes specific extensions to launch_ros.',
    license='Apache License 2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
