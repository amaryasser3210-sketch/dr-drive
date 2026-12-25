from setuptools import find_packages, setup

package_name = 'amr_control'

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
    maintainer='basant',
    maintainer_email='basantaref32@gmail.com',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'motion_controller_node = amr_control.motion_controller_node:main',
            'mission_fsm_node = amr_control.mission_fsm_node:main',
            'fake_world_node = amr_control.fake_world_node:main',
            'run_checker = amr_control.run_checker:main',
            'run_logger = amr_control.run_logger:main',
        ],
    },
)
