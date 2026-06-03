import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, LifecycleNode
from launch.actions import EmitEvent, LogInfo, RegisterEventHandler, AppendEnvironmentVariable
from launch_ros.event_handlers import OnStateTransition
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from launch.events import matches_action
from ament_index_python.packages import get_package_share_directory
from tf_transformations import quaternion_from_euler

# Preset koordináták (csak a védelem kedvéért marad itt, a Python script amúgy felülírja)
WORLD_PRESETS = {
    'home.sdf': {
        'r1': {'x': '-4.5', 'y': '4.2',  'yaw': '1.5708'},
        'r2': {'x': '2.4',  'y': '-6.0', 'yaw': '2.3562'}
    }
}

def generate_robot_spawns(context, *args, **kwargs):
    """Izolált OpaqueFunction csak a robotok pozicionálásához és spawnolásához"""
    pkg_multi_robot_navigation = get_package_share_directory('multi_robot_navigation')
    
    world_name = context.perform_substitution(LaunchConfiguration('world'))
    presets = WORLD_PRESETS.get(world_name, WORLD_PRESETS['home.sdf'])

    r1_x = context.perform_substitution(LaunchConfiguration('r1_x'))
    r1_y = context.perform_substitution(LaunchConfiguration('r1_y'))
    r1_yaw = context.perform_substitution(LaunchConfiguration('r1_yaw'))
    r2_x = context.perform_substitution(LaunchConfiguration('r2_x'))
    r2_y = context.perform_substitution(LaunchConfiguration('r2_y'))
    r2_yaw = context.perform_substitution(LaunchConfiguration('r2_yaw'))

    if r1_x == 'auto': r1_x = presets['r1']['x']
    if r1_y == 'auto': r1_y = presets['r1']['y']
    if r1_yaw == 'auto': r1_yaw = presets['r1']['yaw']
    if r2_x == 'auto': r2_x = presets['r2']['x']
    if r2_y == 'auto': r2_y = presets['r2']['y']
    if r2_yaw == 'auto': r2_yaw = presets['r2']['yaw']

    # Kvaterniók számolása a TF-hez
    q1 = quaternion_from_euler(0.0, 0.0, float(r1_yaw))
    q2 = quaternion_from_euler(0.0, 0.0, float(r2_yaw))

    # Csak a Spawn és a TF node-okat adjuk vissza ebből a környezetből
    robot_1_spawn_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_multi_robot_navigation, 'launch', 'spawn_robot.launch.py')),
        launch_arguments={'name': 'robot_1', 'x': str(r1_x), 'y': str(r1_y), 'yaw': str(r1_yaw), 'static_tf': 'false'}.items()
    )

    robot_2_spawn_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_multi_robot_navigation, 'launch', 'spawn_robot.launch.py')),
        launch_arguments={'name': 'robot_2', 'x': str(r2_x), 'y': str(r2_y), 'yaw': str(r2_yaw), 'static_tf': 'false'}.items()
    )

    static_world_transform_1 = Node( 
        package='tf2_ros', executable='static_transform_publisher', name='static_transform', namespace='robot_1',
        condition=IfCondition(LaunchConfiguration('static_map_tf')),
        arguments=[str(r1_x), str(r1_y), '0.0', str(q1[0]), str(q1[1]), str(q1[2]), str(q1[3]), 'world', 'robot_1/map'],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    )

    static_world_transform_2 = Node( 
        package='tf2_ros', executable='static_transform_publisher', name='static_transform', namespace='robot_2',
        condition=IfCondition(LaunchConfiguration('static_map_tf')),
        arguments=[str(r2_x), str(r2_y), '0.0', str(q2[0]), str(q2[1]), str(q2[2]), str(q2[3]), 'world', 'robot_2/map'],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    )

    return [robot_1_spawn_launch, robot_2_spawn_launch, static_world_transform_1, static_world_transform_2]

def generate_launch_description():
    pkg_multi_robot_navigation = get_package_share_directory('multi_robot_navigation')
    nav2_navigation_launch_path = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')

    launchDescriptionObject = LaunchDescription()

    # Gazebo Path környezeti változók
    launchDescriptionObject.add_action(AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', '/home/mate/gazebo_models'))
    pkg_share_path, _ = os.path.split(pkg_multi_robot_navigation)
    launchDescriptionObject.add_action(AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', pkg_share_path))

    # Argumentumok
    launchDescriptionObject.add_action(DeclareLaunchArgument('rviz_config', default_value='navigation.rviz'))
    launchDescriptionObject.add_action(DeclareLaunchArgument('world', default_value='home.sdf'))
    launchDescriptionObject.add_action(DeclareLaunchArgument('use_sim_time', default_value='True'))
    launchDescriptionObject.add_action(DeclareLaunchArgument('static_map_tf', default_value='false'))
    
    launchDescriptionObject.add_action(DeclareLaunchArgument('r1_x', default_value='auto'))
    launchDescriptionObject.add_action(DeclareLaunchArgument('r1_y', default_value='auto'))
    launchDescriptionObject.add_action(DeclareLaunchArgument('r1_yaw', default_value='auto'))
    launchDescriptionObject.add_action(DeclareLaunchArgument('r2_x', default_value='auto'))
    launchDescriptionObject.add_action(DeclareLaunchArgument('r2_y', default_value='auto'))
    launchDescriptionObject.add_action(DeclareLaunchArgument('r2_yaw', default_value='auto'))

    # World launch
    launchDescriptionObject.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_multi_robot_navigation, 'launch', 'world.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world'), 'rviz': 'false'}.items()
    ))

    # OpaqueFunction hívás csak a robotokhoz!
    launchDescriptionObject.add_action(OpaqueFunction(function=generate_robot_spawns))

    # A maradék eredeti, stabil node architektúra (RViz, SLAM, Nav2, Map Merge)
    launchDescriptionObject.add_action(Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', PathJoinSubstitution([pkg_multi_robot_navigation, 'rviz', LaunchConfiguration('rviz_config')])],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    ))

    launchDescriptionObject.add_action(Node(
        package='multi_robot_map_merge', executable='map_merge', name='map_merge', output='screen',
        condition=UnlessCondition(LaunchConfiguration('static_map_tf')),
        parameters=[{'match_confidence_threshold': 0.05, 'map_publish_frequency': 0.5, 'use_sim_time': LaunchConfiguration('use_sim_time')}]
    ))

    # SLAM Toolbox 1
    slam_1 = LifecycleNode(
        parameters=[os.path.join(pkg_multi_robot_navigation, 'config', 'slam_toolbox_mapping_1.yaml'), {'use_lifecycle_manager': False, 'use_sim_time': LaunchConfiguration('use_sim_time')}],
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen', namespace='robot_1',
        remappings=[("/map", "map"), ("/map_metadata", "map_metadata"), ("/slam_toolbox/scan_visualization", "slam_toolbox/scan_visualization"), ("/slam_toolbox/graph_visualization", "slam_toolbox/graph_visualization")]
    )
    launchDescriptionObject.add_action(slam_1)
    launchDescriptionObject.add_action(EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam_1), transition_id=Transition.TRANSITION_CONFIGURE)))
    launchDescriptionObject.add_action(RegisterEventHandler(OnStateTransition(target_lifecycle_node=slam_1, start_state="configuring", goal_state="inactive", entities=[LogInfo(msg="[LifecycleLaunch] Slamtoolbox node is activating."), EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam_1), transition_id=Transition.TRANSITION_ACTIVATE))])))

    # SLAM Toolbox 2
    slam_2 = LifecycleNode(
        parameters=[os.path.join(pkg_multi_robot_navigation, 'config', 'slam_toolbox_mapping_2.yaml'), {'use_lifecycle_manager': False, 'use_sim_time': LaunchConfiguration('use_sim_time')}],
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen', namespace='robot_2',
        remappings=[("/map", "map"), ("/map_metadata", "map_metadata"), ("/slam_toolbox/scan_visualization", "slam_toolbox/scan_visualization"), ("/slam_toolbox/graph_visualization", "slam_toolbox/graph_visualization")]
    )
    launchDescriptionObject.add_action(slam_2)
    launchDescriptionObject.add_action(EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam_2), transition_id=Transition.TRANSITION_CONFIGURE)))
    launchDescriptionObject.add_action(RegisterEventHandler(OnStateTransition(target_lifecycle_node=slam_2, start_state="configuring", goal_state="inactive", entities=[LogInfo(msg="[LifecycleLaunch] Slamtoolbox node is activating."), EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam_2), transition_id=Transition.TRANSITION_ACTIVATE))])))

    # Nav2 Nodes
    launchDescriptionObject.add_action(IncludeLaunchDescription(PythonLaunchDescriptionSource(nav2_navigation_launch_path), launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'), 'namespace': '/robot_1', 'params_file': os.path.join(pkg_multi_robot_navigation, 'config', 'navigation_1.yaml'), 'slam': 'True', 'use_localization': 'False', 'use_composition': 'False', 'autostart': 'True', 'use_namespace': 'True'}.items()))
    launchDescriptionObject.add_action(IncludeLaunchDescription(PythonLaunchDescriptionSource(nav2_navigation_launch_path), launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'), 'namespace': '/robot_2', 'params_file': os.path.join(pkg_multi_robot_navigation, 'config', 'navigation_2.yaml'), 'slam': 'True', 'use_localization': 'False', 'use_composition': 'False', 'autostart': 'True', 'use_namespace': 'True'}.items()))

    # Relays
    launchDescriptionObject.add_action(Node(package='topic_tools', executable='relay', name='relay_tf_1', output='screen', arguments=['tf', 'robot_1/tf'], parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]))
    launchDescriptionObject.add_action(Node(package='topic_tools', executable='relay', name='relay_tf_static_1', output='screen', arguments=['tf_static', 'robot_1/tf_static'], parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]))
    launchDescriptionObject.add_action(Node(package='topic_tools', executable='relay', name='relay_tf_2', output='screen', arguments=['tf', 'robot_2/tf'], parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]))
    launchDescriptionObject.add_action(Node(package='topic_tools', executable='relay', name='relay_tf_static_2', output='screen', arguments=['tf_static', 'robot_2/tf_static'], parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]))

    return launchDescriptionObject