from glob import glob
from setuptools import setup
pkg = 'scara_gazebo'
setup(
    name=pkg, version='0.1.0', packages=[pkg],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + pkg]),
                ('share/' + pkg, ['package.xml']),
                ('share/' + pkg + '/worlds', glob('worlds/*.sdf')),
                ('share/' + pkg + '/config', glob('config/*.yaml'))],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'twin_node = scara_gazebo.twin_node:main',
        'zones_to_sdf = scara_gazebo.zones_to_sdf:main',
    ]},
)
