from setuptools import find_packages, setup

package_name = 'kuka_kr6_algorithm'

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
    maintainer='kuba',
    maintainer_email='kuba@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pick_and_place_node = kuka_kr6_algorithm.pick_and_place:main',
            'dynamic_obstacle_test = kuka_kr6_algorithm.dynamic_obstacle_test:main',
        ],
    },
)
