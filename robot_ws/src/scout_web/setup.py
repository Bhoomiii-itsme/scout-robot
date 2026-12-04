import os
from glob import glob

from setuptools import setup

package_name = 'scout_web'


def static_files():
    out = []
    for d, _subdirs, files in os.walk('static'):
        if files:
            out.append((os.path.join('share', package_name, d), [os.path.join(d, f) for f in files]))
    return out


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/scripts', glob('scripts/*')),
    ] + static_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Capstone Team',
    maintainer_email='194589962+Bhoomiii-itsme@users.noreply.github.com',
    description='Scout robot web console',
    license='MIT',
    entry_points={'console_scripts': [
        'web_console = scout_web.web_console:main',
        'radio_link = scout_web.radio_link:main',
        'operator_drive = scout_web.operator_drive:main',
    ]},
)
