from glob import glob
from setuptools import setup
pkg = 'scara_perception'
setup(
    name=pkg, version='0.1.0', packages=[pkg],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + pkg]),
                ('share/' + pkg, ['package.xml']),
                ('share/' + pkg + '/config', glob('config/*.yaml'))],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    entry_points={'console_scripts': [
        'person_detector = scara_perception.person_detector_node:main',
        'depth_intrusion = scara_perception.depth_intrusion_node:main',
    ]},
)
