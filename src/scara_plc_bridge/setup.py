from glob import glob
from setuptools import setup
pkg = 'scara_plc_bridge'
setup(
    name=pkg, version='0.1.0', packages=[pkg],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + pkg]),
                ('share/' + pkg, ['package.xml']),
                ('share/' + pkg + '/config', glob('config/*.yaml')),
                ('share/' + pkg + '/plc', glob('plc/*'))],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    entry_points={'console_scripts': [
        'plc_bridge = scara_plc_bridge.plc_bridge_node:main',
        'mock_plc = scara_plc_bridge.mock_plc_server:main',
    ]},
)
