from typing import List, Optional
import os
from pathlib import Path

from launch import (
    LaunchContext,
    LaunchDescription,
    LaunchDescriptionEntity,
)
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import LogInfo, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

class MyLaunchDescriptionEntity(LaunchDescriptionEntity):
    def visit(
        self, context: "LaunchContext"
    ) -> Optional[List["LaunchDescriptionEntity"]]:
        entities = []

        robot_config = LaunchConfiguration("robot").perform(context)
        if robot_config.startswith("auto."):
            is_automatic = True
            robot_name = robot_config[5:]
        else:
            is_automatic = False
            robot_name = robot_config

        entities.append(
            LogInfo(
                msg=f"Starting RMCS on robot '{robot_config}'{'(automatic)' if is_automatic else ''} -> {robot_name}.yaml"
            )
        )

        # Prefer source config so edits in rmcs_ws/src take effect without reinstalling.
        def find_workspace_root() -> Path:
            path = Path(__file__).resolve()
            for parent in [path] + list(path.parents):
                if parent.name == "rmcs_ws":
                    return parent
            return Path.cwd()

        workspace_root = find_workspace_root()
        source_config = os.path.join(
            str(workspace_root), "src", "rmcs_bringup", "config", robot_name + ".yaml"
        )
        install_config = os.path.join(
            FindPackageShare("rmcs_bringup").perform(context),
            "config",
            robot_name + ".yaml",
        )
        config_path = source_config if os.path.exists(source_config) else install_config

        entities.append(LogInfo(msg=f"Using config: {config_path}"))

        entities.append(
            Node(
                package="rmcs_executor",
                executable="rmcs_executor",
                parameters=[config_path],
                respawn=True,
                respawn_delay=1.0,
                output="screen",
            )
        )
        demo_launch_path = os.path.join(
            FindPackageShare("arm_moveit_config").perform(context),
            "launch",
            "demo.launch.py"
        )
        
        entities.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(demo_launch_path),
                launch_arguments={
                    "use_rviz": LaunchConfiguration("use_rviz")
                }.items(),
            )
        )
       

        return entities


def generate_launch_description():
    ld = LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="false"),
            MyLaunchDescriptionEntity(),
        ]
    )

    return ld
