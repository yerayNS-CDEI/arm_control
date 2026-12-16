from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    AppendEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml
import os

def launch_setup(context, *args, **kwargs):

    # Initialize Arguments
    ur_type = LaunchConfiguration("ur_type")
    safety_limits = LaunchConfiguration("safety_limits")
    safety_pos_margin = LaunchConfiguration("safety_pos_margin")
    safety_k_position = LaunchConfiguration("safety_k_position")
    # General arguments
    controllers_file = LaunchConfiguration("controllers_file")
    initial_positions_file = LaunchConfiguration("initial_positions_file")
    prefix = LaunchConfiguration("prefix")
    tf_prefix = LaunchConfiguration("tf_prefix")
    start_joint_controller = LaunchConfiguration("start_joint_controller")
    initial_joint_controller = LaunchConfiguration("initial_joint_controller")
    stack_launch_rviz = LaunchConfiguration("stack_launch_rviz")
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    # My arguments
    mode = LaunchConfiguration("mode")
    publish_controller_odom_tf = LaunchConfiguration("publish_controller_odom_tf")

    stack_launch_rviz_enabled = (
        context.perform_substitution(stack_launch_rviz).strip().lower() == "true"
    )

    initial_joint_controllers = PathJoinSubstitution(
        [FindPackageShare("navi_wall"), "config", controllers_file]
    )
    configured_joint_controllers = RewrittenYaml(
        source_file=initial_joint_controllers,
        param_rewrites={
            'should_publish_tf': publish_controller_odom_tf,
            'should_publish_odom': publish_controller_odom_tf,
        },
        convert_types=True,
    )

    # Get package share directories for Gazebo resource lookup.
    arm_pkg_share = FindPackageShare("arm_control").find("arm_control")
    navi_wall_pkg_share = FindPackageShare("navi_wall").find("navi_wall")

    initial_positions_file_abs = PathJoinSubstitution(
        [FindPackageShare("arm_control"), "config", initial_positions_file]
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("arm_control"), "rviz", "view_robot.rviz"]
    )

    if mode.perform(context).strip() == "arm":
        description_file = "ur.urdf.xacro"
        description_file_path = PathJoinSubstitution(
            [FindPackageShare("arm_control"), "urdf", description_file]
        )
    elif mode.perform(context).strip() == "full":
        description_file = "mobile_manipulator.urdf.xacro"
        description_file_path = PathJoinSubstitution(
            [FindPackageShare("navi_wall"), "navi_wall_description/description", description_file]
        )
    else:
        raise RuntimeError("Mode not recognized, please select 'full' or 'arm'")
        
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            description_file_path,
            " ",
            "safety_limits:=",
            safety_limits,
            " ",
            "safety_pos_margin:=",
            safety_pos_margin,
            " ",
            "safety_k_position:=",
            safety_k_position,
            " ",
            "name:=",
            "ur",
            " ",
            "ur_type:=",
            ur_type,
            " ",
            "prefix:=",
            prefix,
            " ",
            "tf_prefix:=",
            tf_prefix,
            " ",
            "sim_gazebo:=false",
            " ",
            "sim_ignition:=true",
            " ",
            "simulation_controllers:=",
            configured_joint_controllers,
            " ",
            "initial_positions_file:=",
            initial_positions_file_abs,
            " ",
            "simulation:=true",
            " ",
            "use_mock_hardware:=true",
        ]
    )
    robot_description = {"robot_description": ParameterValue(value=robot_description_content, value_type=str)}

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"use_sim_time": True}, robot_description],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": True}],
    )

    joint_state_broadcaster_spawner = Node(
        package="navi_wall",
        executable="controller_spawner.py",  # survives lost replies (see the script)
        arguments=["joint_state_broadcaster", "--controller-manager", "controller_manager"],
    )

    # Delay rviz start after `joint_state_broadcaster`
    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node],
        ),
    )

    # There may be other controllers of the joints, but this is the initially-started one
    initial_joint_controller_spawner_started = Node(
        package="navi_wall",
        executable="controller_spawner.py",  # survives lost replies (see the script)
        arguments=[initial_joint_controller, "-c", "controller_manager"],
        condition=IfCondition(start_joint_controller),
    )
    initial_joint_controller_spawner_stopped = Node(
        package="navi_wall",
        executable="controller_spawner.py",  # survives lost replies (see the script)
        arguments=[initial_joint_controller, "-c", "controller_manager", "--stopped"],
        condition=UnlessCondition(start_joint_controller),
    )

    world = LaunchConfiguration('world_file')

    # Per-world spawn pose, mirroring navi_wall/launch/sim.launch.py base mode.
    # The default (2,-2) is open floor in most worlds, but lands inside furniture
    # in the AWS worlds; use canonical interior waypoints for those. z matches the
    # base platform spawn height so the mobile manipulator drops onto the floor.
    world_name = context.perform_substitution(LaunchConfiguration('world')).strip()
    if world_name == 'bookstore':
        spawn_x, spawn_y = '-1.04', '5.24'
    elif world_name == 'small_house':
        spawn_x, spawn_y = '0.0', '0.0'
    else:
        spawn_x, spawn_y = '2.0', '-2.0'
    spawn_z = '0.22'


    # Gazebo nodes
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            ])
        ),
        launch_arguments={
            'gz_args': ['-r ', world],
            # "gui": gazebo_gui,
             'on_exit_shutdown': 'true'
        }.items(),
        condition=IfCondition(PythonExpression(["'", mode, "' == 'arm'"])),
    )

    # Spawn robot
    gazebo_spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_ur",
        arguments=[ "-topic", "robot_description",
                   '-x', spawn_x,
                   '-y', spawn_y,
                   '-z', spawn_z,
                #    '-robot_namespace','arm'
                   ],
        output="screen",
    )
    
    # Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
        condition=IfCondition(PythonExpression(["'", mode, "' == 'arm'"])),
    )

    # Set GZ_SIM_RESOURCE_PATH so Gazebo can find package:// URIs for meshes
    set_gz_arm_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(arm_pkg_share),
    )
    set_gz_navi_wall_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(navi_wall_pkg_share),
    )

    # Also set IGN_GAZEBO_RESOURCE_PATH for backwards compatibility
    set_ign_arm_resource_path = AppendEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=os.path.dirname(arm_pkg_share),
    )
    set_ign_navi_wall_resource_path = AppendEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=os.path.dirname(navi_wall_pkg_share),
    )

    nodes_to_start = [
        set_gz_arm_resource_path,
        set_gz_navi_wall_resource_path,
        set_ign_arm_resource_path,
        set_ign_navi_wall_resource_path,
        robot_state_publisher_node,
        joint_state_broadcaster_spawner,
        initial_joint_controller_spawner_stopped,
        initial_joint_controller_spawner_started,
        gazebo,
        bridge,
        gazebo_spawn_robot,
    ]

    if stack_launch_rviz_enabled:
        nodes_to_start.append(delay_rviz_after_joint_state_broadcaster_spawner)

    return nodes_to_start


def generate_launch_description():
    declared_arguments = []
    # UR specific arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur_type",
            description="Type/series of used UR robot.",
            choices=[
                "ur3",
                "ur3e",
                "ur5",
                "ur5e",
                "ur7e",
                "ur10",
                "ur12e",
                "ur10e",
                "ur16e",
                "ur20",
                "ur30",
            ],
            default_value="ur5e",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_limits",
            default_value="true",
            description="Enables the safety limits controller if true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_pos_margin",
            default_value="0.15",
            description="The margin to lower and upper limits in the safety controller.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_k_position",
            default_value="20",
            description="k-position factor in the safety controller.",
        )
    )
    # General arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "controllers_file",
            default_value="mobile_manipulator_controllers.yaml",
            description="YAML file with the controllers configuration.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "publish_controller_odom_tf",
            default_value="false",
            description="Override controller YAMLs so the controller publishes odom and TF.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "initial_positions_file",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("arm_control"),
                    "config",
                    "initial_positions.yaml",
                ]
            ),
            description="YAML file (absolute path) with the robot's initial joint positions.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tf_prefix",
            default_value='""',
            description="Prefix of the joint names, useful for \
        multi-robot setup. If changed than also joint names in the controllers' configuration \
        have to be updated.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "prefix",
            default_value='""',
            description="Prefix of the joint names, useful for \
        multi-robot setup. If changed than also joint names in the controllers' configuration \
        have to be updated.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "start_joint_controller",
            default_value="true",
            description="Enable headless mode for robot control",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "initial_joint_controller",
            default_value="joint_trajectory_controller",
            description="Robot controller to start.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument("stack_launch_rviz", default_value="true", description="Launch the stack RViz?")
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "gazebo_gui", default_value="true", description="Start gazebo with GUI?"
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "mode", default_value="full", description="Launch mode full|arm", choices=['full', 'arm'],
        )
        
    )

    default_world = os.path.join(
        get_package_share_directory("navi_wall"),
        'worlds', 'empty_world',
        'empty_world.world'
        )
      
    declared_arguments.append(
        DeclareLaunchArgument(
        'world_file',
        default_value=default_world,
        description='World to load'
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'world',
            default_value='warehouse',
            description='World name used to pick a per-world spawn pose for the robot.',
        )
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
