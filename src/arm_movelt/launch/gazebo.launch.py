from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch.substitutions import Command
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_arm_model = get_package_share_directory('arm_model')
    pkg_arm_movelt = get_package_share_directory('arm_movelt')
    
    xacro_file = os.path.join(pkg_arm_model, 'urdf', 'robot_arm.gazebo.xacro')
    robot_description = Command(['xacro ', xacro_file])

    controllers_file = os.path.join(pkg_arm_model, 'config', 'ros2_gazebo_control.yaml')

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster','--controller-manager','/controller_manager','--ros-args','--params-file', controllers_file],
        output='screen'
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller','--controller-manager','/controller_manager','--ros-args','--params-file', controllers_file],
        output='screen'
    )

    move_group_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_arm_movelt, 'launch', 'move_group.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    moveit_rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_arm_movelt, 'launch', 'moveit_rviz.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Set to "false" to run headless.'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={'paused':'false','use_sim_time':'true','gui': LaunchConfiguration('gui')}.items()
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description,'use_sim_time': True}],
            output='screen'
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-entity', 'robot_arm', '-topic', 'robot_description'],
            output='screen'
        ),
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
        RegisterEventHandler(
            OnProcessExit(
                target_action=arm_controller_spawner,
                on_exit=[
                    TimerAction(period=2.0, actions=[move_group_launch]),
                    TimerAction(period=5.0, actions=[moveit_rviz_launch]),
                ],
            )
        ),
    ])
