from setuptools import find_packages, setup

package_name = 'follower'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/follower.launch.py']),
        ('share/' + package_name + '/config', ['config/mpc2.yaml']),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='alexey',
    maintainer_email='alexey.a.shiryaev@gmail.com',
    description='Follower car MPC controller',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'servo_driver = follower.servo_driver:main',
            'distance = follower.distance:main',
            'distance3 = follower.distance3:main',
            'motor_driver = follower.motor_driver:main',
            'controller = follower.controller:main',
            'motor_teleop = follower.motor_teleop:main',
            'motor_test = follower.motor_test:main',
            'mpc = follower.mpc:main',
            'mpc2 = follower.mpc2:main',
            'camera = follower.camera:main',
            'pixy2_driver = follower.pixy2_driver:main',
            'speed = follower.speed:main',
        ],
    },
)
