from glob import glob
from setuptools import setup

package_name = 'omni_vision'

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
    ],
    install_requires=['setuptools', 'numpy', 'opencv-python', 'pyyaml'],
    zip_safe=True,
    maintainer='omni3x',
    maintainer_email='dev@omni3x.local',
    description='Visi Omni-3X',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'image_rectifier = omni_vision.image_rectifier_node:main',
        'floor_seg = omni_vision.floor_seg_node:main',
        'box_detector = omni_vision.box_detector_node:main',
        'calibrate_camera = omni_vision.calibration:main',
        'merge_datasets = omni_vision.merge_cli:main',
        'train_export = omni_vision.train_export:main',
    ]},
)
