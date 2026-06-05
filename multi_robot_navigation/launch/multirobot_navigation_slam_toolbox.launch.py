import os
import shutil
import jinja2
from tf_transformations import quaternion_from_euler

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, EmitEvent, LogInfo, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from launch.events import matches_action
from ament_index_python.packages import get_package_share_directory

def append_gz_sim_resource_path(path):
    if not path:
        return
    if not os.path.isdir(path):
        return
    current = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if current:
        os.environ["GZ_SIM_RESOURCE_PATH"] = current + os.pathsep + path
    else:
        os.environ["GZ_SIM_RESOURCE_PATH"] = path

def generate_launch_description():

    # to check, if newest version is running:
    print("\n\n" + "="*50)
    print("HELLO! MULTI-ROBOT DYNAMIC LAUNCH IS RUNNING!")
    print("="*50 + "\n\n")

    # ========================================================================
    # 1. ROBOT CONFIGURATION LIST (Add as many robots as you want here!)
    # ========================================================================
    ROBOTS = [
        {'name': 'robot_1', 'x': -0.57, 'y': 2.19, 'yaw': 1.5708, 'color': '255; 0; 0'},      # Red
        {'name': 'robot_2', 'x': 2.42, 'y': 2.39, 'yaw': 2.3562, 'color': '25; 255; 0'},      # Green
        # {'name': 'robot_3', 'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'color': '0; 150; 255'},          # Blue
    ]

    # Calculate quaternions for all robots dynamically
    for robot in ROBOTS:
        robot['quaternion'] = quaternion_from_euler(0.0, 0.0, robot['yaw'])

    # ========================================================================
    # 2. FILE PATHS & DIRECTORIES
    # ========================================================================
    pkg_multi_robot_navigation = get_package_share_directory('multi_robot_navigation')
    
    gazebo_models_path = os.path.expanduser("~/gazebo_models")
    append_gz_sim_resource_path(gazebo_models_path)
    gazebo_models_path, ignore_last_dir = os.path.split(pkg_multi_robot_navigation)
    append_gz_sim_resource_path(gazebo_models_path)

    nav2_navigation_launch_path = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')
    
    rviz_config_arg = DeclareLaunchArgument('rviz_config', default_value='navigation.rviz', description='RViz config file')
    world_arg = DeclareLaunchArgument('world', default_value='home.sdf', description='Name of Gazebo world file')
    sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='True', description='Flag to enable use_sim_time')
    static_tf_arg = DeclareLaunchArgument('static_map_tf', default_value='false', description='Apply static transform world -> odom')

    # ========================================================================
    # 3. STARTUP CLEANUP & JINJA2 PREPARATION
    # ========================================================================
    slam_template_path = os.path.join(pkg_multi_robot_navigation, 'config', 'slam_toolbox_mapping_template.yaml.jinja')
    nav_template_path = os.path.join(pkg_multi_robot_navigation, 'config', 'navigation_template.yaml.jinja')
    rviz_template_path = os.path.join(pkg_multi_robot_navigation, 'rviz', 'navigation_template.rviz.jinja')

    temp_dir = '/tmp/multi_robot_yamls'
    if os.path.exists(temp_dir):
        shutil.rmtree(temp_dir) # Wipe previous run's files
    os.makedirs(temp_dir)       # Create fresh directory

    # Load templates into memory
    with open(slam_template_path, 'r') as f:
        slam_template = jinja2.Template(f.read())
    with open(nav_template_path, 'r') as f:
        nav_template = jinja2.Template(f.read())
    with open(rviz_template_path, 'r') as f:
        rviz_template = jinja2.Template(f.read())

    # Render and save the dynamic RViz file
    rviz_config_file = os.path.join(temp_dir, 'dynamic_navigation.rviz')
    with open(rviz_config_file, 'w') as f:
        f.write(rviz_template.render(robots=ROBOTS))

    # ========================================================================
    # 4. STATIC LAUNCH ARGUMENTS & GLOBAL NODES (Only spawned once)
    # ========================================================================
    launch_actions = []

    launch_actions.extend([
        rviz_config_arg,
        world_arg,
        sim_time_arg,
        static_tf_arg,

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_multi_robot_navigation, 'launch', 'world.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'), 'rviz': 'false'}.items()
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen', 
            arguments=['-d', rviz_config_file], # Pointing dynamically to generated rviz file
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
        ),
        Node(
            package='multi_robot_map_merge',
            executable='map_merge',
            name='map_merge',
            output='screen',
            condition=UnlessCondition(LaunchConfiguration('static_map_tf')),
            parameters=[
                {'match_confidence_threshold': 0.05,
                 'map_publish_frequency': 0.5,
                 'use_sim_time': LaunchConfiguration('use_sim_time'),
                 'robot_names': [r['name'] for r in ROBOTS]} # Dynamic names array
            ]
        )
    ])

    # ========================================================================
    # 5. DYNAMIC ROBOT LOOP (Generates files and nodes for 'n' robots)
    # ========================================================================
    spawn_delay_timer = 30.0 # First robot spawns at 30 seconds

    for robot in ROBOTS:
        r_name = robot['name']
        
        # --- Generate Temp YAML Files ---
        rendered_slam_yaml = slam_template.render(robot_name=r_name)
        rendered_nav_yaml = nav_template.render(robot_name=r_name)

        slam_params_file = os.path.join(temp_dir, f'{r_name}_slam_toolbox.yaml')
        nav_params_file = os.path.join(temp_dir, f'{r_name}_navigation.yaml')

        with open(slam_params_file, 'w') as f:
            f.write(rendered_slam_yaml)
        with open(nav_params_file, 'w') as f:
            f.write(rendered_nav_yaml)

        # --- Gazebo Spawner ---
        robot_spawn = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_multi_robot_navigation, 'launch', 'spawn_robot.launch.py')),
            launch_arguments={'name': r_name, 'x': str(robot['x']), 'y': str(robot['y']), 'yaw': str(robot['yaw']), 'static_tf': 'false'}.items()
        )
        launch_actions.append(TimerAction(period=spawn_delay_timer, actions=[robot_spawn]))
        spawn_delay_timer += 3.0 # Add 3 seconds for the next robot so Gazebo doesn't freeze

        # --- Transforms & Relays ---
        launch_actions.append(Node( 
            package='tf2_ros', executable='static_transform_publisher', name='static_transform', namespace=r_name,
            condition=IfCondition(LaunchConfiguration('static_map_tf')),
            arguments=[str(robot['x']), str(robot['y']), '0.0', str(robot['quaternion'][0]), str(robot['quaternion'][1]), str(robot['quaternion'][2]), str(robot['quaternion'][3]), 'world', f'{r_name}/map'],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
        ))

        launch_actions.append(Node(package='topic_tools', executable='relay', name=f'relay_tf_{r_name}', output='screen', arguments=['tf', f'{r_name}/tf'], parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]))
        launch_actions.append(Node(package='topic_tools', executable='relay', name=f'relay_tf_static_{r_name}', output='screen', arguments=['tf_static', f'{r_name}/tf_static'], parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]))

        # --- SLAM Toolbox Lifecycle Orchestration ---
        slam_node = LifecycleNode(
            parameters=[slam_params_file, {'use_lifecycle_manager': False, 'use_sim_time': LaunchConfiguration('use_sim_time')}],
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen', namespace=r_name,
            remappings=[("/map", "map"), ("/map_metadata", "map_metadata"), ("/slam_toolbox/scan_visualization", "slam_toolbox/scan_visualization"), ("/slam_toolbox/graph_visualization", "slam_toolbox/graph_visualization")]
        )
        
        launch_actions.append(slam_node)
        launch_actions.append(EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam_node), transition_id=Transition.TRANSITION_CONFIGURE)))
        launch_actions.append(RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=slam_node, start_state="configuring", goal_state="inactive",
            entities=[LogInfo(msg=f"[LifecycleLaunch] SLAM node for {r_name} is activating."), EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam_node), transition_id=Transition.TRANSITION_ACTIVATE))]
        )))

        # --- Nav2 Bringup ---
        launch_actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_navigation_launch_path),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'), 'namespace': f'/{r_name}', 'params_file': nav_params_file, 'slam': 'True', 'use_localization': 'False', 'use_composition': 'False', 'autostart': 'True', 'use_namespace': 'True'}.items()
        ))

    return LaunchDescription(launch_actions)