from setuptools import setup
import os
from glob import glob

package_name = 'zur_perception_calibration'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob('myLaunch/*.py')),
        (os.path.join('share', package_name), glob('config/*.rviz')),
        (os.path.join('share', package_name), glob('calibrationFiles/*.csv'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='florian',
    maintainer_email='kitteflo@students.zhaw.ch',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'select_points = zur_perception_calibration.select_points:main',
            'run_calibration = zur_perception_calibration.run_calibration:main',
        ],
    },
)
