from setuptools import find_packages, setup

package_name = 'sorting_executor'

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
    maintainer='lee',
    maintainer_email='leexian7137@outlook.com',
    description='Clean executor base package with read-only robot state publishing.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'aubo_joint_state_publisher_node = sorting_executor.aubo_joint_state_publisher_node:main',
        ],
    },
)
