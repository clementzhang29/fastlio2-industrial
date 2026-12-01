from setuptools import setup

pkg = 'fastlio2_px4_bridge'

setup(
    name=pkg,
    version='0.1.0',
    packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@todo.todo',
    description='Bridge: FAST-LIO odometry (ENU) -> PX4 VehicleMocapOdometry (NED)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = ' + pkg + '.bridge_node:main',
        ],
    },
)
