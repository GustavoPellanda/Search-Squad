"""Independent SLAM per robot with measured initial alignment and one fused /map.

The parent supplies robots, raw sensors, encoder TF and command protection.
Only initialization queries Gazebo poses; no observations or graph constraints
are exchanged between the individual SLAM estimators.
"""
import os
from math import radians

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Filter structural scans, estimate three trajectories and merge replaceable grids."""
    share = get_package_share_directory('shared_mapping')
    with open(os.path.join(share, 'config', 'scout_slam.yaml'), encoding='utf-8') as stream:
        base_parameters = yaml.safe_load(stream)['slam_toolbox']['ros__parameters']
    fleet_parameters = os.path.join(share, 'config', 'parallel_mapping.yaml')
    actions = [Node(
        package='shared_mapping',
        executable='slam_frontend',
        name='slam_frontend',
        parameters=[fleet_parameters],
        output='screen',
    )]
    for robot in ('scout', 'explorer_1', 'explorer_2'):
        parameters = dict(base_parameters)
        parameters.update({
            'map_frame': 'map' if robot == 'scout' else robot + '/slam_map',
            'odom_frame': robot + '/odom',
            'base_frame': robot + '/base_footprint',
            'scan_topic': '/' + robot + '/scan_mapping',
            'map_name': '/' + robot + '/local_map',
            'enable_interactive_mode': False,
            'use_map_saver': False,
            # Parallel walls weakly constrain longitudinal scan matching. Prefer
            # nearby encoder predictions during laser matching.
            'distance_variance_penalty': 0.01,
            'angle_variance_penalty': 0.10,
        })
        if robot != 'scout':
            # A loop correction could move earlier scans relative to the fixed
            # anchor that aligns this Explorer's map to the Scout map.
            parameters['do_loop_closing'] = False
            # Keep the encoder position on the coarse grid: 0.24 m on each
            # side is an exact multiple of the 0.02 m coarse translation step.
            parameters['correlation_search_space_dimension'] = 0.48
            # Door jambs can dominate overlap during the turn into a room.
            # Search +/-1 degree around the encoder prediction, then refine
            # within half a coarse step. Both passes include their center.
            parameters['coarse_search_angle_offset'] = radians(1.0)
            parameters['coarse_angle_resolution'] = radians(1.0)
            parameters['fine_search_angle_offset'] = radians(0.25)
            parameters['use_response_expansion'] = False
            # Karto requires the beam count to exceed this value before it
            # classifies a cell. Two observations can mark a thin wall.
            parameters['min_pass_through'] = 1
        actions.append(Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            namespace=robot,
            parameters=[parameters],
            output='screen',
        ))
    actions.append(Node(
        package='shared_mapping',
        executable='map_fusion',
        name='map_fusion',
        parameters=[fleet_parameters],
        output='screen',
    ))
    return LaunchDescription(actions)
