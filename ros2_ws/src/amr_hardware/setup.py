from setuptools import find_packages, setup

package_name = 'amr_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/hardware_drivers.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='basant',
    maintainer_email='basantaref32@gmail.com',
    description='AMR-LNS hardware sensor drivers (USB camera + ESP32 UART bridge)',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_driver = amr_hardware.camera_driver:main',
            'esp32_bridge = amr_hardware.esp32_bridge:main',
            'imu_driver = amr_hardware.imu_driver:main',
            'motor_driver = amr_hardware.motor_driver:main',
            'range_driver = amr_hardware.range_driver:main',
            'web_image_viewer = amr_hardware.web_image_viewer:main',
            'wheel_encoder_driver = amr_hardware.wheel_encoder_driver:main',
        ],
    },
)
