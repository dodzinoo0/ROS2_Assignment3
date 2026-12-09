import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gz_share = get_package_share_directory('arm_gazebo')

    serial_port = LaunchConfiguration('serial_port')
    baudrate = LaunchConfiguration('baudrate')
    dry_run = LaunchConfiguration('dry_run')
    use_rviz = LaunchConfiguration('use_rviz')
    use_serial = LaunchConfiguration('use_serial')
    auto_loop = LaunchConfiguration('auto_loop')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={'use_rviz': use_rviz}.items(),
    )

    pick_and_place_server = Node(
        package='arm_controller',
        executable='pick_and_place_server',
        name='pick_and_place_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'arrival_tolerance_mm': 15,
            'move_duration_sec': 3.0,
            'gripper_wait_sec': 1.5,
        }],
    )

    pick_and_place_client = Node(
        package='arm_controller',
        executable='pick_and_place_client',
        name='pick_and_place_client',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'pick_x': 0.1,
            'pick_y': 0.0,
            'pick_z': 0.2,
            'drop_x': 0.2,
            'drop_y': 0.1,
            'drop_z': 0.05,
            'startup_delay_sec': 4.0,
            'cycle_delay_sec': 1.5,
        }],
        condition=IfCondition(auto_loop),
    )

    hardware_bridge = Node(
        package='arm_hardware_bridge',
        executable='serial_bridge_node',
        name='serial_bridge_node',
        output='screen',
        parameters=[{
            'serial_port': serial_port,
            'baudrate': baudrate,
            'dry_run': dry_run,
        }],
        condition=IfCondition(use_serial),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'auto_loop',
            default_value='true',
            description='Automatically repeat pick-and-place cycles until stopped (Ctrl+C)',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 alongside Gazebo',
        ),
        DeclareLaunchArgument(
            'use_serial',
            default_value='true',
            description='Launch the Arduino serial bridge node',
        ),
        DeclareLaunchArgument(
            'dry_run',
            default_value='true',
            description='If true, log serial frames without opening a physical serial port',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyACM0',
            description='Arduino USB serial port (e.g. /dev/ttyACM0 or /dev/ttyUSB0)',
        ),
        DeclareLaunchArgument(
            'baudrate',
            default_value='115200',
            description='Serial baud rate matching the Arduino sketch',
        ),
        sim_launch,
        pick_and_place_server,
        pick_and_place_client,
        hardware_bridge,
    ])
