from setuptools import setup

name = 'simple_ik'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'humanoid_kinematics.urdf']),
    ],
    entry_points={'console_scripts': [
        'ik_node = simple_ik.ik_node:main',
        'fk_node = simple_ik.fk_node:main',
        'walk_node = simple_ik.walk_node:main',
    ]},
)
