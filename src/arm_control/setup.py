from setuptools import find_packages, setup

package_name = 'arm_control'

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
    maintainer='Maria',
    maintainer_email='your-email@example.com',
    description='Arm control nodes',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_publisher = arm_control.arm_publisher:main',
            'hardware_bridge = arm_control.hardware_bridge:main',
            'arm_gui = arm_control.arm_gui:main',
            'pick_and_place_server = arm_control.pick_and_place_server:main',
        ],
    },
)
