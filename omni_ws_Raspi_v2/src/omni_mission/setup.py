from glob import glob
from setuptools import setup

package_name = 'omni_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='omni3x',
    maintainer_email='dev@omni3x.local',
    description='Misi Omni-3X',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['omni_mission = omni_mission.mission_node:main']},
)
