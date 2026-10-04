# Combined bringup launcher initializing Gazebo warehouse simulation, Nav2 navigation, and MoveIt 2 arm planning.
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    use_sim_time = LaunchConfiguration("use_sim_time")

    mars_share = get_package_share_directory("mars")

    robot_xacro = os.path.join(
        mars_share,
        "description",
        "robot.urdf.xacro",
    )

    srdf_file = os.path.join(
        mars_share,
        "config",
        "moveit",
        "warehouse.srdf",
    )

    kinematics_file = os.path.join(
        mars_share,
        "config",
        "moveit",
        "kinematics.yaml",
    )

    controllers_file = os.path.join(
        mars_share,
        "config",
        "moveit",
        "moveit_controllers.yaml",
    )

    moveit_config = (
        MoveItConfigsBuilder(
            "robot",
            package_name="mars",
        )
        .robot_description(
            file_path=robot_xacro,
            mappings={
                "use_ros2_control": "true",
                "sim_mode": "true",
                "variant": "follower",
                "enable_static_cam": "false",
                "enable_wrist_cam": "false",
            },
        )
        .robot_description_semantic(
            file_path=srdf_file
        )
        .robot_description_kinematics(
            file_path=kinematics_file
        )
        .planning_pipelines(
            pipelines=["ompl"]
        )
        .joint_limits(
            file_path=os.path.join(
                mars_share,
                "config",
                "moveit",
                "joint_limits.yaml",
            )
        )
        .trajectory_execution(
            file_path=controllers_file,
            moveit_manage_controllers=False,
        )
        .to_moveit_configs()
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": use_sim_time,
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
            ),
            move_group_node,
        ]
    )
