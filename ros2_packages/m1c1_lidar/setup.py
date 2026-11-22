from setuptools import setup

setup(
    name='m1c1_lidar', version='0.1.0', packages=['m1c1_lidar'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/m1c1_lidar']),
                ('share/m1c1_lidar', ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='jiaqingyang', maintainer_email='jiaqingyang@example.com',
    description='M1C1 Mini compact UDP LaserScan driver', license='Apache-2.0',
    entry_points={'console_scripts': ['m1c1_lidar = m1c1_lidar.node:main']},
)
