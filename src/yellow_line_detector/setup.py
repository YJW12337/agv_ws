from glob import glob
from setuptools import setup

package_name = 'yellow_line_detector'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yu',
    maintainer_email='yu@todo.todo',
    description='Detect a yellow guide line in the Orbbec RGB stream',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'yellow_line_detector_node = yellow_line_detector.yellow_line_detector_node:main',
            'yellow_line_avoid_node = yellow_line_detector.yellow_line_avoid_node:main',
            'route_segment_gate_node = yellow_line_detector.route_segment_gate_node:main',
        ],
    },
)
