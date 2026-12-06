import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory("arm_grip_descr")
    sim_share = get_package_share_directory("arm_grip_sim")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    default_xacro = os.path.join(desc_share, "urdf", "arm_grip.urdf.xacro")
    default_controllers = os.path.join(sim_share, "config", "controllers.yaml")
    world_path = os.path.join(sim_share, "worlds", "arm_grip_world.sdf")

    xacro_arg = DeclareLaunchArgument("urdf_file", default_value=default_xacro)
    controllers_arg = DeclareLaunchArgument("controllers_file", default_value=default_controllers)

    robot_desc = ParameterValue(
        Command([
            FindExecutable(name="xacro"),
            " ",
            LaunchConfiguration("urdf_file"),
            " ",
            "controllers_file:=",
            LaunchConfiguration("controllers_file"),
        ]),
        value_type=str,
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_path}"}.items(),
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_desc}],
        output="screen",
    )

    spawn_arm = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-name", "arm3", "-topic", "robot_description", "-z", "0.0"],
        output="screen",
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    spawn_jsb = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster"],
                output="screen",
            )
        ],
    )

    spawn_arm_ctrl = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["arm_controller"],
                output="screen",
            )
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
    )

    return LaunchDescription([
        xacro_arg,
        controllers_arg,
        gz_sim,
        rsp,
        spawn_arm,
        clock_bridge,
        spawn_jsb,
        spawn_arm_ctrl,
        rviz,
    ])