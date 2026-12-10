import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_nav2_dir = get_package_share_directory('nav2_bringup')
    pkg_av_navigation_dir = get_package_share_directory('av_navigation')

    # Declare launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False',
        description='Use simulation time'
    )
    
    declare_autostart = DeclareLaunchArgument(
        'autostart',
        default_value='True',
        description='Automatically start lifecycle nodes'
    )
    
    declare_map = DeclareLaunchArgument(
        'map',
        default_value='gdc_3n',
        description='Map name (without .yaml extension)'
    )

    # Get launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    map_name = LaunchConfiguration('map')

    # Print map name
    print(f"Map name: {map_name}")

    # Resolve map and config from the installed package share dir (works in any
    # workspace, including airfield containers). Requires setup.py to install
    # the maps/ and config/ data files.
    map_yaml_file = PathJoinSubstitution([
        os.path.join(pkg_av_navigation_dir, 'maps'),
        [map_name, '.yaml']
    ])

    nav2_config_file = os.path.join(pkg_av_navigation_dir, 'config', 'nav2.yaml')

    localization_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_dir, 'launch', 'localization_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'map': map_yaml_file,
            'params_file': nav2_config_file,
            'use_composition': 'False',
        }.items()
    )

    # Explicitly launch the servers used by map/waypoint navigation. The
    # upstream bringup also starts graph routing, whose configure step crashes
    # on this car and takes AMCL down when sharing a component container.
    # Separate processes keep localization independent of navigation servers.
    server_specs = [
        ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_smoother', 'smoother_server', []),
        ('nav2_planner', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_collision_monitor', 'collision_monitor', []),
        ('nav2_bt_navigator', 'bt_navigator', []),
        ('nav2_waypoint_follower', 'waypoint_follower', []),
        ('opennav_docking', 'opennav_docking', []),
    ]
    def navigation_servers(context):
        parameter_files = [nav2_config_file]
        if map_name.perform(context) == 'roundabout':
            parameter_files.append(os.path.join(pkg_av_navigation_dir, 'config', 'roundabout_safety.yaml'))
        navigation_nodes = []
        lifecycle_nodes = []
        for package, executable, velocity_remaps in server_specs:
            name = 'docking_server' if package == 'opennav_docking' else executable
            lifecycle_nodes.append(name)
            navigation_nodes.append(Node(
                package=package,
                executable=executable,
                name=name,
                output='screen',
                parameters=[*parameter_files, {
                    'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                }],
                remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')] + velocity_remaps,
            ))
        navigation_nodes.append(Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                'autostart': ParameterValue(autostart, value_type=bool),
                'node_names': lifecycle_nodes,
            }],
        ))
        return navigation_nodes

    # Twist to Ackermann converter node
    # Converts Nav2's cmd_vel output to ackermann_curvature_drive for VESC driver
    twist_to_ackermann_node = Node(
        package='av_navigation',
        executable='twist_to_ackermann',
        name='twist_to_ackermann_converter',
        output='screen',
        parameters=[{
            'input_topic': 'cmd_vel',  # Nav2 controller output
            'output_topic': '/ackermann_curvature_drive',  # VESC driver input
            'wheelbase': 0.324,  # meters, should match vesc.lua config
            'max_curvature': 1.25,  # 1/meters (inverse of minimum turning radius ~0.8m)
        }]
    )

    ld = LaunchDescription()

    # Add launch argument declarations
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_autostart)
    ld.add_action(declare_map)
    
    # Add nodes and other launch actions
    # Keep Nav2's map file argument scoped to the included launch.
    ld.add_action(GroupAction(actions=[localization_launch_cmd]))
    ld.add_action(OpaqueFunction(function=navigation_servers))
    ld.add_action(twist_to_ackermann_node)

    return ld
