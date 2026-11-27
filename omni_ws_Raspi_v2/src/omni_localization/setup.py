from glob import glob
from setuptools import setup

package_name = 'omni_localization'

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
    install_requires=['setuptools', 'numpy', 'pyyaml'],
    zip_safe=True,
    maintainer='omni3x',
    maintainer_email='dev@omni3x.local',
    description='Lokalisasi Omni-3X',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'tag_localizer = omni_localization.tag_localizer:main',
        'check_tag_coverage = omni_localization.check_tag_coverage:main',
    ]},
)
