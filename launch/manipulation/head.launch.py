from launch import LaunchDescription
from launch.substitutions import EnvironmentVariable, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterFile


def generate_launch_description() -> LaunchDescription:
    """Start the head reference server and its cmd_vel client."""
    manipulation_parameters = PathJoinSubstitution(
        [EnvironmentVariable("ROBOT_BRINGUP_PATH"), "parameters", "manipulation"]
    )

    # HEAD REF SERVER
    head_ref = ComposableNodeContainer(
        name="head_ref_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        output="log",
        composable_node_descriptions=[
            ComposableNode(
                package="head_ref",
                plugin="head_ref::HeadReference",
                name="head_ref",
                parameters=[
                    ParameterFile(
                        PathJoinSubstitution([manipulation_parameters, "head_server.yaml"]), allow_substs=True
                    )
                ],
                remappings=[
                    ("/neck/references", "neck/references"),
                    ("/neck/measurements", "neck/measurements"),
                    ("pan_controller/command", "neck_pan/command"),
                    ("tilt_controller/command", "neck_tilt/command"),
                ],
            ),
        ],
    )

    # head_ref_client_look_around = Node(
    #     package="head_ref",
    #     executable="look_around_client",
    #     name="head_ref_client_look_around",
    #     output="log",
    #     parameters=[
    #         ParameterFile(
    #             PathJoinSubstitution([manipulation_parameters, "head_look_around_client.yaml"]), allow_substs=True
    #         )
    #     ],
    #     remappings=[("/cmd_vel", "base/references")],
    # )

    head_ref_client_cmd_vel = Node(
        package="head_ref",
        executable="cmd_vel_client",
        name="head_ref_client_cmd_vel",
        output="log",
        parameters=[
            ParameterFile(
                PathJoinSubstitution([manipulation_parameters, "head_cmd_vel_client.yaml"]), allow_substs=True
            )
        ],
        remappings=[("/cmd_vel", "base/references")],
    )

    return LaunchDescription([head_ref, head_ref_client_cmd_vel])
