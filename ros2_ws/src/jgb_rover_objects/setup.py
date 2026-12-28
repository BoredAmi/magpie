import os
from glob import glob

from setuptools import setup

package_name = 'jgb_rover_objects'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/networks', glob('networks/*')),
    ] + [(os.path.join('share', package_name, d), glob(d + '/*')) for d in glob('models/*')],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ami',
    maintainer_email='127254505+BoredAmi@users.noreply.github.com',
    description='Find small objects on the floor and remember them, for jgb_rover.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'object_detector = jgb_rover_objects.object_detector:main',
            'object_memory = jgb_rover_objects.object_memory:main',
            'spawn_objects = jgb_rover_objects.spawn_objects:main',
            'generate_dataset = jgb_rover_objects.generate_dataset:main',
            'eval_detector = jgb_rover_objects.eval_detector:main',
            'compare_detectors = jgb_rover_objects.compare_detectors:main',
            'eval_memory = jgb_rover_objects.eval_memory:main',
        ],
    },
)
