from glob import glob
from setuptools import setup
pkg = 'scara_calibration'
setup(
    name=pkg, version='0.1.0', packages=[pkg],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + pkg]),
                ('share/' + pkg, ['package.xml']),
                ('share/' + pkg + '/config', glob('config/*.yaml')),
                ('share/' + pkg + '/launch', glob('launch/*.py'))],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    entry_points={'console_scripts': [
        'capture = scara_calibration.capture_node:main',
        'publish_extrinsics = scara_calibration.publish_extrinsics_node:main',
        'marker_offset_calib = scara_calibration.marker_offset_calib:main',
        'auto_calib = scara_calibration.auto_calib:main',
    ]},
)
