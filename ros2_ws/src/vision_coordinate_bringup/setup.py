from setuptools import find_packages, setup

package_name = 'vision_coordinate_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/system.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lee',
    maintainer_email='leexian7137@outlook.com',
    description='Launch files for the YOLO coordinate publisher.',
    license='TODO: License declaration',
    tests_require=['pytest'],
)
