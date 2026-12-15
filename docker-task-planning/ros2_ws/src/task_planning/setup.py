"""Configure the task planning package."""
from setuptools import setup

setup(
    name='task_planning',
    version='0.1.0',
    packages=['task_planning'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/task_planning']),
        ('share/task_planning', ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'planning_node = task_planning.planning_node:main',
    ]},
)
