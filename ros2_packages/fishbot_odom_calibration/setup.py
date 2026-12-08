from setuptools import setup

name = 'fishbot_odom_calibration'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['measure = fishbot_odom_calibration.gui:main']},
)
