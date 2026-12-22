from glob import glob

from setuptools import setup

package = 'amr_mission'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package}']),
        (f'share/{package}', ['package.xml']),
        (f'share/{package}/config', glob('config/*.yaml')),
        (f'share/{package}/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Warehouse missions for AMR-0',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'mission_runner = amr_mission.mission_runner:main',
    ]},
)
