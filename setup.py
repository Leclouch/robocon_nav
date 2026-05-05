from setuptools import find_packages, setup

package_name = 'robocon_nav'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wafdan',
    maintainer_email='dantatakiyya@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 1. The Driver (PID Controller)
            'pid_driver = robocon_nav.relative_pid_node:main',
            
            # 2. The Co-Pilot (Strategy/Navigator)
            'strategy_copilot = robocon_nav.jetson_navigator:main',

            # 3. The Mock Hardware (Teensy Simulator)
            'mock_teensy = robocon_nav.mock_teensy:main',
        ],
    },
)
