from setuptools import find_packages, setup

package_name = 'amr_localization'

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
    description='AMR-LNS state estimation',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'localization_node = amr_localization.localization_node:main',
        ],
    },
)
