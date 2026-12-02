from setuptools import find_packages, setup

package_name = 'mkem1883_controller'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MKEM1883 Group 4',
    maintainer_email='group4@utm.my',
    description='Behaviour-based robot controllers (Priority, Action-Selection, DAMN Voting) for MKEM1883 Assignment 1.',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'controller = mkem1883_controller.controller_node:main',
        ],
    },
)
