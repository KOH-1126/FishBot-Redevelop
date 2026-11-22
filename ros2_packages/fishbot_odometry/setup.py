from glob import glob

from setuptools import setup

setup(
    name='fishbot_odometry',
    version='0.1.0',
    packages=['fishbot_odometry'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/fishbot_odometry']),
        ('share/fishbot_odometry', ['package.xml', 'README.md']),
        ('share/fishbot_odometry/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='jiaqingyang',
    maintainer_email='jiaqingyang@example.com',
    description='FishBot odometry TF broadcaster',
    license='Apache-2.0',
    entry_points={
        'console_scripts': ['odom_tf = fishbot_odometry.odom_tf:main'],
    },
)
