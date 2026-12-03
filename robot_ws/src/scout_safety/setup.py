from setuptools import setup

package_name = 'scout_safety'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Capstone Team',
    maintainer_email='194589962+Bhoomiii-itsme@users.noreply.github.com',
    description='Scout robot safety layer',
    license='MIT',
    entry_points={'console_scripts': [
        'cmd_vel_gate = scout_safety.cmd_vel_gate:main',
        'safety_monitor = scout_safety.safety_monitor:main',
    ]},
)
