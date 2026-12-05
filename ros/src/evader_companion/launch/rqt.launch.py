"""Open the saved EvaderSim rqt layout. Needs a display (XQuartz on the Mac)."""

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Launch rqt with the packaged EvaderSim perspective."""
    perspective = PathJoinSubstitution(
        [FindPackageShare("evader_companion"), "perspectives", "evadersim.perspective"]
    )
    return LaunchDescription(
        [
            ExecuteProcess(
                cmd=["rqt", "--perspective-file", perspective],
                output="screen",
            )
        ]
    )
