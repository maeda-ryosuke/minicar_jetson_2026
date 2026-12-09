from glob import glob
from setuptools import find_packages, setup

package_name = 'minicar_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ryosuke',
    maintainer_email='ryosuke@users.noreply.github.com',
    description='Minicar bringup package',
    license='TODO',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        # 起動時に共分散付きの /initialpose を出し、止まっている間 AMCL に照合させる
        'amcl_static_update_node = minicar_bringup.amcl_static_update_node:main',
    ]},
)
