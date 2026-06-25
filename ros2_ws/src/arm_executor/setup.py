from setuptools import find_packages, setup

package_name = 'arm_executor'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lee',
    maintainer_email='leexian7137@outlook.com',
    description='AUBO SDK based arm execution service for move_above.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'aubo_arm_executor_node = arm_executor.aubo_arm_executor_node:main',
        ],
    },
)
