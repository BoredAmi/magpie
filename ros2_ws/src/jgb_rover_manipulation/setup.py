from setuptools import setup

package_name = 'jgb_rover_manipulation'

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
    description='Grasp IK and reachability study for the SO-101 arm on jgb_rover.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'reachability_study = jgb_rover_manipulation.reachability_study:main',
        ],
    },
)
