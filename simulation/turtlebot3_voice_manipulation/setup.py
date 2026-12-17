from glob import glob

from setuptools import setup

name = 'turtlebot3_voice_manipulation'

setup(
    name=name,
    version='1.0.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.py')),
        ('share/' + name + '/worlds', glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        f'{node} = {name}.{node}:main' for node in (
            'whisper_node', 'command_parser_node', 'object_detection_node',
            'navigation_node', 'manipulation_node', 'mission_manager_node', 'say')
    ]},
)
