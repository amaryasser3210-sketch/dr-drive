from setuptools import find_packages, setup

package_name = 'amr_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='basant',
    maintainer_email='basantaref32@gmail.com',
    description='AMR-LNS lane and obstacle detection',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lane_detection_node = amr_perception.lane_detection_node:main',
            'lane_logic = amr_perception.lane_logic:main',
            'obstacle_detection_node = amr_perception.obstacle_detection_node:main',
            'test_camera_pub = amr_perception.test_camera_pub:main',
            'test_lane_sub = amr_perception.test_lane_sub:main',
        ],
    },
)
