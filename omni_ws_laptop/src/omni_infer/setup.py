from glob import glob
from setuptools import setup

package_name = 'omni_infer'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/models', glob('models/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'numpy', 'opencv-python', 'pyyaml'],
    zip_safe=True,
    maintainer='omni3x',
    maintainer_email='dev@omni3x.local',
    description='Inferensi kotak Omni-3X (laptop)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'infer = omni_infer.infer_node:main',
    ]},
)
