import os
import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution,
    EqualsSubstitution,
    LaunchConfiguration,
    NotSubstitution,
    OrSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, LifecycleNode
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_asv_sim = get_package_share_directory('asv_simulator')

    # GZ_SIM_RESOURCE_PATH and GZ_SIM_SYSTEM_PLUGIN_PATH are set by the package's
    # ament environment hooks (hooks/*.dsv.in): source install/setup.bash first.

    world = LaunchConfiguration('world')
    is_viana = EqualsSubstitution(world, 'viana_port')
    world_file = PathJoinSubstitution([pkg_asv_sim, 'worlds', [world, '.sdf']])
    rviz_config = PathJoinSubstitution([
        pkg_asv_sim, 'configs', LaunchConfiguration('rviz_config')
    ])
    map_yaml_file = os.path.join(pkg_asv_sim, 'map', 'map.yaml')

    # Start physics independently. Gazebo's combined mode can wait for GUI
    # startup before loading the world, which also blocks entity creation.
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-s -r -v 4 "', world_file, '"'],
        }.items(),
    )
    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '-v', '3',
             '--render-engine-gui', LaunchConfiguration('gui_render_engine')],
        condition=IfCondition(AndSubstitution(
            NotSubstitution(LaunchConfiguration('headless')), LaunchConfiguration('start_gz_gui')
        )),
        output='screen',
    )

    # -------------------------------------------------------------------------
    # OPTIONAL DYNAMIC MODEL SPAWN
    #
    # No dynamic vehicle is spawned by default. Each flag includes the same
    # dedicated spawn_*.launch.py that can also be invoked later by the user.
    # Every include has an isolated launch-configuration scope, so generic
    # child arguments such as x/y/z cannot leak from one model into another.
    # Fixed entity names preserve topics, controllers and buoyancy filters.
    # -------------------------------------------------------------------------
    def optional_spawn_launch(launch_file, enabled, **configurations):
        return GroupAction(
            scoped=True,
            forwarding=False,
            launch_configurations={'world': world, **configurations},
            condition=IfCondition(enabled),
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_asv_sim, 'launch', launch_file)
                    )
                )
            ],
        )

    # Initial poses come from configs/scenes/<scene>.yaml (scene defaults to the
    # world name). An entity missing from the file keeps its spawn_*.launch.py default.
    def spawn_entities(context):
        scene = LaunchConfiguration('scene').perform(context) or world.perform(context)
        scene_file = scene if os.path.isabs(scene) else os.path.join(
            pkg_asv_sim, 'configs', 'scenes', f'{scene}.yaml')
        with open(scene_file, encoding='utf-8') as stream:
            poses = yaml.safe_load(stream) or {}

        def pose(entity):
            values = poses.get(entity) or {}
            return {key: str(float(values[key]))
                    for key in ('x', 'y', 'z', 'roll', 'pitch', 'yaw') if key in values}

        return [
            optional_spawn_launch(
                'spawn_tug_boat.launch.py', LaunchConfiguration('spawn_tug_boat'),
                **pose('tug_boat')),
            optional_spawn_launch(
                'spawn_uav.launch.py', LaunchConfiguration('spawn_uav'),
                external_control=LaunchConfiguration('x500_external_control'),
                **pose('x500')),
            optional_spawn_launch(
                'spawn_uuv.launch.py', LaunchConfiguration('spawn_uuv'),
                **pose('uuv')),
            optional_spawn_launch(
                'spawn_durius.launch.py',
                OrSubstitution(is_viana, LaunchConfiguration('spawn_durius')),
                spawn_entity=NotSubstitution(is_viana),
                **pose('durius')),
            optional_spawn_launch(
                'spawn_nautilus.launch.py', LaunchConfiguration('spawn_nautilus'),
                **pose('nautilus')),
            # The turbine is only part of ocean_world (its odometry bridge is too).
            optional_spawn_launch(
                'spawn_windturbine.launch.py',
                AndSubstitution(EqualsSubstitution(world, 'ocean_world'),
                                LaunchConfiguration('spawn_windturbine')),
                **pose('windturbine')),
        ]

    windturbine_imu_topic = [
        '/world/', world, '/model/floating_windturbine/link/platform/sensor/imu_sensor/imu',
    ]
    windturbine_navsat_topic = [
        '/world/', world, '/model/floating_windturbine/link/platform/sensor/navsat_sensor/navsat',
    ]
    windturbine_visualization = GroupAction(
        condition=IfCondition(EqualsSubstitution(world, 'ocean_world')),
        actions=[
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='windturbine_sensor_bridge',
                arguments=[
                    '/floating_windturbine/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                    [*windturbine_imu_topic, '@sensor_msgs/msg/Imu[gz.msgs.IMU'],
                    [*windturbine_navsat_topic, '@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat'],
                ],
                remappings=[
                    (windturbine_imu_topic, '/floating_windturbine/imu/data'),
                    (windturbine_navsat_topic, '/floating_windturbine/gps/fix'),
                ],
                output='screen',
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_asv_sim, 'launch', 'vehicle_tf.launch.py')
                ),
                launch_arguments={'world': world, 'model': 'floating_windturbine'}.items(),
            ),
        ],
    )
    # Global bridge. Entity-specific bridges live in their spawn launch files.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen'
    )

    a36_gps_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='a36_gps_bridge',
        arguments=['/a36_ocean_infinity/gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat'],
        condition=IfCondition(OrSubstitution(is_viana, EqualsSubstitution(world, 'ocean_world'))),
    )

    # 3. Map Server (Lifecycle Node)
    map_server = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        namespace ='',
        name='map_server',
        output='screen',
        parameters=[
            {'yaml_filename': map_yaml_file},
            {'frame_id': 'map'},
            {'topic_name': 'map'},
            {'use_sim_time': True}
        ],
    )

    # 4. Lifecycle Manager (Attiva automaticamente il map_server)
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'node_names': ['map_server']}
        ]
    )

    # Nodo RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(AndSubstitution(
            LaunchConfiguration('start_rviz'),
            OrSubstitution(
                NotSubstitution(LaunchConfiguration('headless')),
                LaunchConfiguration('rviz_with_headless'),
            ),
        )),
        arguments=['-d', rviz_config, '-f', world],
        parameters=[{'use_sim_time': True}], # 
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='ocean_world',
            choices=['ocean_world', 'viana_port', 'cadiz_bay'],
            description='World to load from the simulator package.',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo without its GUI.',
        ),
        DeclareLaunchArgument(
            'start_gz_gui',
            default_value='true',
            description='Open the Gazebo GUI. The simulation server is always started.',
        ),
        DeclareLaunchArgument(
            'start_rviz',
            default_value='true',
            description='Open RViz when permitted by the headless settings.',
        ),
        DeclareLaunchArgument(
            'rviz_with_headless', default_value='false',
            description='Keep RViz open when the Gazebo GUI is disabled with headless.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value='vessel_viz.rviz',
            description='RViz configuration file inside the simulator configs directory.',
        ),
        DeclareLaunchArgument(
            'gui_render_engine',
            default_value='ogre',
            description='Rendering engine used by the Gazebo GUI.',
        ),
        DeclareLaunchArgument(
            'spawn_tug_boat',
            default_value='false',
            description='Include the tug_boat spawn launcher.',
        ),
        DeclareLaunchArgument(
            'spawn_uav',
            default_value='false',
            description='Include the x500 UAV spawn launcher.',
        ),
        DeclareLaunchArgument(
            'x500_external_control',
            default_value='false',
            description='Spawn X500 without the local Gazebo velocity controller.',
        ),
        DeclareLaunchArgument(
            'spawn_uuv',
            default_value='false',
            description='Include the BlueROV2 Heavy spawn launcher.',
        ),
        DeclareLaunchArgument(
            'spawn_durius',
            default_value='false',
            description='Optionally spawn DURIUS with the main simulator.',
        ),
        DeclareLaunchArgument(
            'spawn_nautilus',
            default_value='false',
            description='Optionally spawn Nautilus with the main simulator.',
        ),
        DeclareLaunchArgument(
            'spawn_windturbine',
            default_value='true',
            description='Spawn the floating wind turbine (ocean_world only).',
        ),
        DeclareLaunchArgument(
            'scene',
            default_value='',
            description='Initial poses: a name in configs/scenes/ or a YAML path. Empty = the world name.',
        ),
        gz_sim,
        gz_gui,
        OpaqueFunction(function=spawn_entities),
        windturbine_visualization,
        bridge,
        a36_gps_bridge,

        # Map server / SLAM restano disabilitati per ora.
        # map_server,
        # lifecycle_manager,

        rviz_node,
    ])
