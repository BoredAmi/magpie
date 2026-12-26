from setuptools import setup

package_name = 'jgb_rover_tasks'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ami',
    maintainer_email='127254505+BoredAmi@users.noreply.github.com',
    description='Picking up small objects with jgb_rover: camera-guided approach, grasp, grasp check.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pick_object = jgb_rover_tasks.pick_object:main',
            'manipulation_server = jgb_rover_tasks.manipulation_server:main',
            'tidy_test = jgb_rover_tasks.tidy_test:main',
            'pick_test = jgb_rover_tasks.pick_test:main',
        ],
    },
)
