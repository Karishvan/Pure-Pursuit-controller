from setuptools import setup
import os

package_name = 'forza_follower'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), ['e7_floor5.csv']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='karishvan',
    maintainer_email='karishvanragunathan@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'follower_node = forza_follower.follower_node:main',
            'logger_node = forza_follower.waypoint_logger:main'
        ],
    },
)
