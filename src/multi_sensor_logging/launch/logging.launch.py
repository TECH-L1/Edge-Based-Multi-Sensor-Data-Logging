"""logging.launch.py — Multi-sensor logging launch file.

Starts:
  1. ros2 bag record  (/imu/data, /gps/fix, /camera/image_raw,
                       /camera2/image_raw, /scout/velocity, /scout/status,
                       /ouster/points, /ouster/imu → MCAP)
  2. imu_node         (VectorNav VN-100T, 400 Hz)
  3. gps_node         (u-blox EVK-M91, 10 Hz)
  4. camera_node      (ArduCam /dev/video0, 1280x800 30fps)
  5. camera_node2     (ArduCam /dev/video2, 1280x800 30fps)
  6. scout_node       (Scout Mini CAN, Protocol V2)
  7. ouster_node      (Ouster OS1-16-A2, 169.254.80.145, 1024x10)

Parameters: share/multi_sensor_logging/config/params.yaml
Output:     sessions/YYYYMMDD_HHMMSS/
"""
import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from launch.event_handlers import OnProcessStart
from launch.actions import RegisterEventHandler, EmitEvent

_WS          = "/home/asecorin/Desktop/Multi_sensor_logging_ROS_260314"
_SESSION     = datetime.now().strftime("%Y%m%d_%H%M%S")
_SESSION_DIR = f"{_WS}/sessions/{_SESSION}"
_PARAMS      = os.path.join(
    get_package_share_directory("multi_sensor_logging"), "config", "params.yaml"
)


def generate_launch_description() -> LaunchDescription:
    bag_record = ExecuteProcess(
        cmd=[
            "ros2", "bag", "record",
            "/imu/data", "/gps/fix",
            "/camera/image_raw", "/camera2/image_raw",
            "/scout/velocity", "/scout/status",
            "/points", "/imu",
            "-o", f"{_SESSION_DIR}/bag",
            "--storage", "mcap",
        ],
        output="screen",
        name="bag_record",
    )

    imu_node = Node(
        package="multi_sensor_logging",
        executable="imu_node",
        name="imu_node",
        parameters=[_PARAMS, {"session_dir": _SESSION_DIR}],
        output="screen",
    )

    gps_node = Node(
        package="multi_sensor_logging",
        executable="gps_node",
        name="gps_node",
        parameters=[_PARAMS, {"session_dir": _SESSION_DIR}],
        output="screen",
    )

    camera_node = Node(
        package="multi_sensor_logging",
        executable="camera_node",
        name="camera_node",
        parameters=[_PARAMS, {"session_dir": _SESSION_DIR}],
        output="screen",
    )

    camera_node2 = Node(
        package="multi_sensor_logging",
        executable="camera_node",
        name="camera_node2",
        parameters=[_PARAMS, {"session_dir": _SESSION_DIR}],
        remappings=[("/camera/image_raw", "/camera2/image_raw")],
        output="screen",
    )

    scout_node = Node(
        package="multi_sensor_logging",
        executable="scout_node",
        name="scout_node",
        parameters=[_PARAMS, {"session_dir": _SESSION_DIR}],
        output="screen",
    )

    foxglove_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        parameters=[{
            "port": 8765,
            "address": "0.0.0.0",
        }],
        output="screen",
    )

    ouster_node = LifecycleNode(
        package="ouster_ros",
        executable="os_driver",
        name="os_driver",
        namespace="",
        parameters=[_PARAMS],
        output="screen",
    )

    ouster_configure = RegisterEventHandler(
        OnProcessStart(
            target_action=ouster_node,
            on_start=[
                TimerAction(
                    period=8.0,
                    actions=[
                        EmitEvent(event=ChangeState(
                            lifecycle_node_matcher=lambda node: node is ouster_node,
                            transition_id=Transition.TRANSITION_CONFIGURE,
                        )),
                    ],
                ),
            ],
        )
    )

    ouster_activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=ouster_node,
            goal_state="inactive",
            entities=[
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=lambda node: node is ouster_node,
                    transition_id=Transition.TRANSITION_ACTIVATE,
                )),
            ],
        )
    )

    return LaunchDescription([
        bag_record,
        TimerAction(period=1.0, actions=[imu_node, gps_node, camera_node, scout_node]),
        TimerAction(period=3.0, actions=[camera_node2]),
        TimerAction(period=2.0, actions=[foxglove_node]),
        ouster_node,
        ouster_configure,
        ouster_activate,
    ])
