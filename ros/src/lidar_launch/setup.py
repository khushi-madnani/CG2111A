from setuptools import setup

package_name = 'lidar_launch'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, package_name + '.lidar'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='Custom LIDAR node',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_node = lidar_launch.lidar_node:main',
        ],
    },
)
