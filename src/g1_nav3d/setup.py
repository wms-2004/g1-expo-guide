from glob import glob

from setuptools import setup

package_name = 'g1_nav3d'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/tools', glob('tools/*.py')),
        ('share/' + package_name + '/tools', glob('tools/*.sh')),
        ('share/' + package_name + '/web', glob('web/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    extras_require={'duplex': ['websockets>=16,<17']},
    zip_safe=True,
    maintainer='g1 nav',
    description='宇树 G1 三维导航(体素格栅 + 越障规划 + 跟踪)',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'nav3d_waypoints = g1_nav3d.waypoint_node:main',
        'nav3d_waypoint_panel = g1_nav3d.waypoint_panel:main',
        'nav3d_planner = g1_nav3d.planner_node:main',
        'nav3d_controller = g1_nav3d.controller_node:main',
        'nav3d_depth_obstacles = g1_nav3d.depth_obstacles:main',
        'nav3d_tour = g1_nav3d.tour_node:main',
        'nav3d_duplex_bridge = g1_nav3d.duplex_bridge_node:main',
        'nav3d_duplex_body_audio = g1_nav3d.duplex_body_audio:main',
        'nav3d_asr = g1_nav3d.asr_node:main',
        'nav3d_map_edit = g1_nav3d.map_edit_node:main',
    ]},
)
