from setuptools import setup
import os
from glob import glob

package_name = 'zur_perception_evaluation'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob('myLaunch/*.py'))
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
            'evaluate_poses = zur_perception_evaluation.evaluate_poses:main',
            'eval_pt_zed = zur_perception_evaluation.eval_pt_zed:main',
            'eval_pt_lidar = zur_perception_evaluation.eval_pt_lidar:main',
            'eval_pt_fusion = zur_perception_evaluation.eval_pt_fusion:main'
        ],
    },
)
