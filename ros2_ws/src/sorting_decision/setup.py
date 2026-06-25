from setuptools import find_packages, setup

package_name = 'sorting_decision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/sorting_task.yaml']),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='lee',
    maintainer_email='leexian7137@outlook.com',
    description='Clean decision base package placeholder for future redesign.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sorting_decision_node = sorting_decision.sorting_decision_node:main',
        ],
    },
)
