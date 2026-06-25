from setuptools import find_packages, setup

package_name = 'gripper_controller'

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
        ('share/' + package_name + '/config', ['config/gripper_config.yaml']),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='lee',
    maintainer_email='leexian7137@outlook.com',
    description='Formal AUBO gripper IO service controller.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'aubo_gripper_service_node = gripper_controller.aubo_gripper_service_node:main',
        ],
    },
)
