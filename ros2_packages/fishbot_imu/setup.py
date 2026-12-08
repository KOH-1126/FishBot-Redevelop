from setuptools import setup

setup(
    name='fishbot_imu',
    version='0.1.0',
    packages=['fishbot_imu'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/fishbot_imu']),
        ('share/fishbot_imu', ['package.xml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    maintainer='jiaqingyang',
    maintainer_email='jiaqingyang@example.com',
    description='Record and publish FishBot gyroscope samples.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'record_gyro = fishbot_imu.record_gyro:main',
        'measure = fishbot_imu.gui:main',
        'publish_imu = fishbot_imu.publish_imu:main',
        'yaw_trial = fishbot_imu.yaw_trial:main',
        'yaw_fit = fishbot_imu.yaw_fit:main',
        'yaw_rate = fishbot_imu.yaw_rate:main',
    ]},
)
