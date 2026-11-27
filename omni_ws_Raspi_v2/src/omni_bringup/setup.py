from glob import glob
from setuptools import setup

package_name = 'omni_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/systemd', glob('systemd/*')),
        ('share/' + package_name + '/udev', glob('udev/*')),
        ('share/' + package_name + '/scripts', glob('scripts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='omni3x',
    maintainer_email='dev@omni3x.local',
    description='Bringup Omni-3X',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'system_monitor = omni_bringup.system_monitor:main',
        'bag_ring = omni_bringup.bag_ring:main',
        'phase0_monitor = omni_bringup.phase0_monitor:main',
        'sim_stub = omni_bringup.sim_stub:main',
    ]},
)
