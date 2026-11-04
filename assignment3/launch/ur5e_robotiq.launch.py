import os

from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.substitutions import FindPackageShare

from moveit_configs_utils import MoveItConfigsBuilder

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution

from launch_ros.parameter_descriptions import ParameterFile


def generate_launch_description():
    
    # Declarations
    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e", 
            description="Type/Series of used Robot",
        ),
        DeclareLaunchArgument(
            "robot_ip",
            default_value="172.22.22.2",
            description="IP address of the UR robot",
        ), 
        DeclareLaunchArgument(
            "safety_limits", 
            default_value="true",
            description="Enable the safety limits controller if true",
        ), 
        DeclareLaunchArgument(
            "safety_pos_margin",
            default_value="0.15",
            description="The margin to lower and upper limits in the safety controller.",
        ),
        DeclareLaunchArgument(
            "safety_k_position",
            default_value="20",
            description="k-position factor in the safety controller.",
        ),
        DeclareLaunchArgument(
            "runtime_config_package",
            default_value="asbr_description",
            description="Package with the controller's configuration in 'config' folder.",
        ),
         DeclareLaunchArgument(
            "description_package",
            default_value="asbr_description",
            description="Description package with custom/default robot URDF/XACRO files.",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value="asbr.urdf.xacro",
            description="The URDF/XACRO description file with the robot.",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="controllers.yaml",
            description="YAML file with the conroller's configuration.",
        ),
        DeclareLaunchArgument(
            "moveit_config_package",
            default_value="asbr_moveit",
            description="Package of the MoveIt! configuration files.",
        ),
        DeclareLaunchArgument(
            "moveit_config_file",
            default_value="asbr.srdf.xacro",
            description="Package of the MoveIt! configuration files.",
        ),
        DeclareLaunchArgument(
            "kinematics_params_file",
            default_value="kinematics.yaml",
            description="The calibration configuration of the actual robot used.", 
        ),
        DeclareLaunchArgument(
            "joint_limits_file",
            default_value="joint_limits.yaml",
            description="MoveIt joint limits that augment or override the values from the URDF robot_description.",
        ),
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="",
            description="Prefix of the joint names, useful for multi-robot setup",
        ),
        DeclareLaunchArgument(
            "use_mock_hardware",
            default_value="true", 
            description="Start the robot with mock hardware.",
        ),
        DeclareLaunchArgument(
            "fake_sensor_commands", 
            default_value="false",
            description="Enable fake command interfaces for sensors used for simple simulations.",
        ),
        DeclareLaunchArgument(
            "controller_spawner_timeout", 
            default_value="10",
            description="Timeout used when spawning controllers.",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Launch RViz?",
        ),
        DeclareLaunchArgument(
            "headless_mode",
            default_value="true",
            description="Enable headless mode for real robot control.",
        ),
        DeclareLaunchArgument(
            "launch_dashboard_client",
            default_value="false",
            description="Launch Dashboard Client?",
        ),
        DeclareLaunchArgument(
            "use_tool_communication",
            default_value="false",
            description="Only available for e series!",
        ),
        DeclareLaunchArgument(
            "tool_parity",
            default_value="0",
            description="Parity communication for serial communication.",
        ),
        DeclareLaunchArgument(
            "tool_baud_rate",
            default_value="115200",
            description="Baud rate configuration for serial communication",
        ),
        DeclareLaunchArgument(
            "tool_stop_bits",
            default_value="1",
            description="Stop bits configuration for serial communication.",
        ),
        DeclareLaunchArgument(
            "tool_rx_idle_chars", 
            default_value="1.5",
            description="RX (Reciever) idle chars configuration for serial communication.",
        ),
        DeclareLaunchArgument(
            "tool_tx_idle_chars",
            default_value="3.5",
            description="TX (Transmitter) idle chars configuration for serial communication.",
        ),
        DeclareLaunchArgument(
            "tool_device_name",
            default_value="/tmp/ttyUR",
            description="File descriptor for the tool communication device.",
        ),
        DeclareLaunchArgument(
            "tool_tcp_port",
            default_value="54321",
            description="Remote port for the tool's serial device.",
        ),
        DeclareLaunchArgument(
            "tool_voltage",
            default_value="0",
            description="Tool voltage that will be setup.",
        ),
        DeclareLaunchArgument(
            "reverse_ip",
            default_value="172.22.22.10",
            description="IP for the robot controller to communicate back to the driver.",
        ),
        DeclareLaunchArgument(
            "script_command_port",
            default_value="50004",
            description="Port for forwarding URScript commands to the robot.",
        ),
        DeclareLaunchArgument(
            "reverse_port",
            default_value="50001",
            description="Port for sending cyclic instructions from the driver to the robot controller.",
        ),
        DeclareLaunchArgument(
            "script_sender_port",
            default_value="50002",
            description="Interface to query external_control URScript on this port.",
        ),
        DeclareLaunchArgument(
            "trajectory_port", 
            default_value="50003",
            description="Port for trajectory control", 
        ),
        DeclareLaunchArgument(
            "com_port",
            default_value="/dev/ttyUSB0",
            description="Communication port for the gripper",
        ),
    ]


    # Initializations
    ur_type = LaunchConfiguration("ur_type")
    robot_ip = LaunchConfiguration("robot_ip")
    safety_limits = LaunchConfiguration("safety_limits")
    safety_pos_margin = LaunchConfiguration("safety_pos_margin")
    safety_k_position = LaunchConfiguration("safety_k_position")
    runtime_config_package = LaunchConfiguration("runtime_config_package")
    controllers_file = LaunchConfiguration("controllers_file")
    description_package = LaunchConfiguration("description_package")
    description_file = LaunchConfiguration("description_file")
    moveit_config_package = LaunchConfiguration("moveit_config_package")
    moveit_config_file = LaunchConfiguration("moveit_config_file")
    moveit_joint_limits_file = LaunchConfiguration("moveit_joint_limits_file")
    kinematics_params_file = LaunchConfiguration("kinematics_params_file")
    tf_prefix = LaunchConfiguration("tf_prefix")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    fake_sensor_commands = LaunchConfiguration("fake_sensor_commands")
    controller_spawner_timeout = LaunchConfiguration("controller_spawner_timeout")
    launch_rviz = LaunchConfiguration("launch_rviz")
    headless_mode = LaunchConfiguration("headless_mode")
    launch_dashboard_client = LaunchConfiguration("launch_dashboard_client")
    use_tool_communication = LaunchConfiguration("use_tool_communication")
    tool_parity = LaunchConfiguration("tool_parity")
    tool_baud_rate = LaunchConfiguration("tool_baud_rate")
    tool_stop_bits = LaunchConfiguration("tool_stop_bits")
    tool_rx_idle_chars = LaunchConfiguration("tool_rx_idle_chars")
    tool_tx_idle_chars = LaunchConfiguration("tool_tx_idle_chars")
    tool_device_name = LaunchConfiguration("tool_device_name")
    tool_tcp_port = LaunchConfiguration("tool_tcp_port")
    tool_voltage = LaunchConfiguration("tool_voltage")
    reverse_ip = LaunchConfiguration("reverse_ip")
    script_command_port = LaunchConfiguration("script_command_port")
    reverse_port = LaunchConfiguration("reverse_port")
    script_sender_port = LaunchConfiguration("script_sender_port")
    trajectory_port = LaunchConfiguration("trajectory_port")
    com_port = LaunchConfiguration("com_port")

    # get these out of the way
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("asbr_moveit"), "rviz", "view_robot.rviz"]
    )

    description_package_path = get_package_share_directory("asbr_description")
    absolute_xacro_path = os.path.join(description_package_path, "urdf", "asbr.urdf.xacro")
    ros2_controllers_file = os.path.join(get_package_share_directory("asbr_moveit"), "config", "controllers.yaml")
    moveit_controllers_file = os.path.join(get_package_share_directory("asbr_moveit"), "config", "moveit_controllers.yaml")
    
    xacro_mappings = {
        "description_package": "asbr_description",
        "safety_limits": "true",
        "safety_k_position": "20",
        "name": "ur",
        "ur_type": "ur5e",
        "tf_prefix": "",
        "sim_gazebo": "false",
        "use_mock_hardware": "true",
        "fake_sensor_commands": "false",
        "prefix": "",
        "include_ros2_control": "true",
        "simulation_controllers": controllers_file,
    }
    
    srdf_file_name = "asbr.srdf"
    moveit_config = (
        MoveItConfigsBuilder("asbr", package_name="asbr_moveit")        
        .robot_description( file_path=absolute_xacro_path, mappings=xacro_mappings)
        .robot_description_semantic(file_path=f"config/{srdf_file_name}")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )
    asbr_custom_pipeline = {
        "planning_pipelines": ["asbr_pipeline"],
        "default_planning_pipeline": "asbr_pipeline",
        "asbr_pipeline": {
            "planning_plugins": [
                "assignment3/ASBRPlanner"
            ],
            "request_adapters": [
                "default_planning_request_adapters/ResolveConstraintFrames",
                "default_planning_request_adapters/ValidateWorkspaceBounds",
                "default_planning_request_adapters/CheckStartStateBounds",
                "default_planning_request_adapters/CheckStartStateCollision",
            ],
            "response_adapters": [
                "default_planning_response_adapters/AddTimeOptimalParameterization",
                "default_planning_response_adapters/ValidateSolution",
                "default_planning_response_adapters/DisplayMotionPath",
            ],
        }
    }
    moveit_config.planning_pipelines = asbr_custom_pipeline
    
    # Combine all individual dictionary pieces that MoveItConfigsBuilder compiled
    move_group_parameters = [
        moveit_config.to_dict(),
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        moveit_config.planning_pipelines,
        {"use_sim_time": True}
    ]

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=move_group_parameters,
    )

    rviz_node = Node(
        package="rviz2",
        condition=IfCondition(launch_rviz),
        executable="rviz2",
        name="rviz2_moveit",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            {"default_planning_group": "manipulator"},
#            {"ompl": moveit_config.planning_pipelines["ompl"]},
         ],
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )
    
    def controller_spawner(controllers, active=True):
        inactive_flags = ["--inactive"] if not active else []
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                controller_spawner_timeout,
            ]
            + inactive_flags
            + controllers,
        )

    controllers_active = [
        "ur5e_joint_state_broadcaster",
        #"robotiq_joint_state_broadcaster",
        "ur5e_controller",
        #"robotiq_controller"
    ]
    
    controllers_inactive = [
        "io_and_status_controller",
        "speed_scaling_state_broadcaster",
        "force_torque_sensor_broadcaster",
        "scaled_joint_trajectory_controller",
        "forward_velocity_controller",
        "forward_position_controller",
        #"robotiq_activation_controller"
    ]

    controller_spawners = [
        controller_spawner(controllers_active)] + [
        #controller_spawner(controllers_inactive, active=False)
    ]

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": moveit_config.robot_description.get("robot_description")},
            ros2_controllers_file, # Pass the absolute path string directly!
        ],
        output="screen",
    )

    nodes_to_start = [
        move_group_node,
        robot_state_publisher_node,
        controller_manager,
        rviz_node,
    ]   + controller_spawners
    
    return LaunchDescription(declared_arguments +  nodes_to_start)


