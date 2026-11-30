from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "hover_altitude": ("5.0", float),
        "tolerance": ("2.0", float),
        "stale_after": ("1.0", float),
        "hold_time": ("2.0", float),
        "assist_altitude": ("1.5", float),
        "assist_time": ("2.0", float),
        "land_offset": ("1.0", float),
        "search_radius": ("2.0", float),
        "ugv_frame": ("map", str),
        "ugv_pose_topic": ("/ugv/pose", str),
        "ugv_goal_topic": ("/ugv/goal_reached", str),
        "px4_prefix": ("/fmu", str),
        "px4_system_id": ("1", int),
        "csv_path": ("tracking.csv", str),
        "use_sim_time": ("false", bool),
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value) for key, (value, _) in defaults.items()),
        Node(
            package="uav_ugv_tracker", executable="tracker", output="screen",
            parameters=[{key: ParameterValue(LaunchConfiguration(key), value_type=kind)
                         for key, (_, kind) in defaults.items()}],
        ),
    ])
