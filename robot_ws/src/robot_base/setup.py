from glob import glob

from setuptools import setup

package_name = 'robot_base'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Capstone Team',
    maintainer_email='194589962+Bhoomiii-itsme@users.noreply.github.com',
    description='Scout robot base controller and SLAM bring-up',
    license='MIT',
    entry_points={
        'console_scripts': [
            'base_controller = robot_base.base_controller:main',
            'gyro_bias = robot_base.gyro_bias:main',
        ],
    },
)
