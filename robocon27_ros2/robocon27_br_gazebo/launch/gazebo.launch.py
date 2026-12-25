import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

DESC_PKG = 'robocon27_br_description'
CTRL_PKG = 'robocon27_br_control'
GZ_PKG = 'robocon27_br_gazebo'

# How many times to relaunch the Gazebo GUI if it crashes. On WSLg, NVIDIA's D3D12
# driver sometimes fails to create the first OpenGL context ("D3D12: Removing Device"
# -> "Failed to create OpenGL context" -> abort). A second attempt normally succeeds.
GUI_MAX_RESTARTS = 3


def _gui_process(context, attempt):
    """Start the Gazebo GUI (`gz sim -g`); relaunch it if it crashes, shut down if closed."""
    render_engine = LaunchConfiguration('render_engine').perform(context)
    gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '--render-engine', render_engine],
        output='screen',
        name='gazebo_gui',
    )

    def on_gui_exit(event, ctx):
        if ctx.is_shutdown:
            return None
        if event.returncode == 0:
            # Window closed by the user: end the whole launch, like plain `gz sim` does.
            return [Shutdown(reason='Gazebo GUI closed')]
        if attempt < GUI_MAX_RESTARTS:
            return [LogInfo(msg=f'Gazebo GUI exited with code {event.returncode}; '
                                f'restarting it ({attempt + 1}/{GUI_MAX_RESTARTS}). '
                                'Physics keeps running.')] + _gui_process(ctx, attempt + 1)
        return [LogInfo(msg='Gazebo GUI keeps crashing; giving up. Physics keeps running '
                            '(try gpu:=Intel to render the GUI on the iGPU).')]

    return [gui, RegisterEventHandler(OnProcessExit(target_action=gui, on_exit=on_gui_exit))]


def _maybe_start_gui(context):
    headless = '-s' in LaunchConfiguration('gz_args_extra').perform(context).split()
    if headless or LaunchConfiguration('gui').perform(context).lower() != 'true':
        return []
    return _gui_process(context, attempt=0)


def generate_launch_description():
    desc_share = get_package_share_directory(DESC_PKG)
    ctrl_share = get_package_share_directory(CTRL_PKG)
    gz_share = get_package_share_directory(GZ_PKG)
    urdf_path = os.path.join(desc_share, 'urdf', 'robocon2027_urdf_v1_1.urdf')
    controllers_yaml = os.path.join(ctrl_share, 'config', 'controllers.yaml')
    default_world = os.path.join(gz_share, 'worlds', 'robocon2027_arena.sdf')

    # Process through xacro so $(find robocon27_br_control) inside <parameters> resolves cleanly
    robot_description = xacro.process_file(urdf_path).toxml()

    world = LaunchConfiguration('world')
    gz_args_extra = LaunchConfiguration('gz_args_extra')
    render_engine = LaunchConfiguration('render_engine')
    spawn_x = LaunchConfiguration('x')
    spawn_y = LaunchConfiguration('y')
    spawn_z = LaunchConfiguration('z')
    spawn_yaw = LaunchConfiguration('yaw')

    # Server (physics, ros2_control) and GUI run as separate processes, so a GUI crash
    # does not take the simulation down with it; see _maybe_start_gui().
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-s -r --render-engine ', render_engine, ' ', gz_args_extra, ' ', world], 'on_exit_shutdown': 'true'}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'robocon2027',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', spawn_z,
            '-Y', spawn_yaw,
        ],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/world/robocon2027_arena/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        remappings=[('/world/robocon2027_arena/dynamic_pose/info', '/gz_dynamic_poses')],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--param-file', controllers_yaml,
        ],
        output='screen',
    )

    mecanum_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'mecanum_drive_controller',
            '--controller-manager', '/controller_manager',
            '--param-file', controllers_yaml,
        ],
        output='screen',
    )

    lift_position_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'lift_position_controller',
            '--controller-manager', '/controller_manager',
            '--param-file', controllers_yaml,
        ],
        output='screen',
    )

    pod_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'pod_drive_controller',
            '--controller-manager', '/controller_manager',
            '--param-file', controllers_yaml,
        ],
        output='screen',
    )

    launch_actions = [
        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description='Gazebo (Harmonic) world file',
        ),
        DeclareLaunchArgument('gz_args_extra', default_value='', description='Extra gz sim server flags (-s here also means no GUI)'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo GUI (false = headless physics only)'),
        DeclareLaunchArgument(
            'render_engine',
            default_value='ogre2',
            description='Gazebo rendering engine',
        ),
        DeclareLaunchArgument(
            'gpu',
            default_value='NVIDIA',
            description='WSLg only: D3D12 adapter that renders Gazebo (NVIDIA = RTX 3050, Intel = iGPU fallback)',
        ),
        DeclareLaunchArgument('x', default_value='3.15', description='Spawn X (m) in front of Step 1 (x=2.70)'),
        DeclareLaunchArgument('y', default_value='3.50', description='Spawn Y (m) centered on Red stairs y=[3.0, 4.0]'),
        DeclareLaunchArgument('z', default_value='0.02', description='Spawn Z (m)'),
        DeclareLaunchArgument('yaw', default_value='3.14159', description='Spawn yaw (rad, pi faces -X stairs)'),

        # Lets Gazebo resolve package://robocon27_br_description/ and package://robocon27_br_gazebo/ URIs
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_share)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(gz_share)),
    ]

    # On WSLg (/dev/dxg), OpenGL goes through Mesa's D3D12 driver. Pick the GPU explicitly
    # (default: the RTX 3050) instead of relying on whatever the shell exported.
    if os.path.exists('/dev/dxg'):
        launch_actions.extend([
            SetEnvironmentVariable('GALLIUM_DRIVER', 'd3d12'),
            SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME', LaunchConfiguration('gpu')),
            SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        ])

    launch_actions.extend([
        gz_sim,
        OpaqueFunction(function=_maybe_start_gui),
        robot_state_publisher,
        spawn_entity,
        clock_bridge,

        # Wait until Gazebo spawns the robot and boots /controller_manager before loading controllers
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_entity,
                on_exit=[joint_state_broadcaster_spawner],
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[mecanum_drive_spawner, lift_position_spawner, pod_drive_spawner],
            )
        ),
    ])

    return LaunchDescription(launch_actions)
