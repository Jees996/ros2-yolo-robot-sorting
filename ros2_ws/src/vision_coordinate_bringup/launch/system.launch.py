from __future__ import annotations

import select
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


GRASP_TARGET_ABOVE_OFFSETS_M = {
    "fake": 0.10,
    "real": 0.05,
}


def _read_choice(prompt: str, timeout_sec: int, default_value: str) -> str:
    print(prompt, end="", flush=True)

    try:
        readable, _, _ = select.select([sys.stdin], [], [], timeout_sec)
    except (OSError, ValueError):
        readable = []

    if not readable:
        print(f"\n[system.launch] 超时未输入，使用默认值: {default_value}")
        return default_value

    answer = sys.stdin.readline()
    if not answer:
        print(f"[system.launch] 未读取到输入，使用默认值: {default_value}")
        return default_value

    return answer.strip()


def _resolve_robot_mode(raw_value: str) -> str:
    value = raw_value.strip().lower()
    if value in {"ask", ""}:
        answer = _read_choice(
            "机械臂模式: 输入 1 启动实机，10 秒内无输入默认启动模拟器(fake hardware): ",
            timeout_sec=10,
            default_value="fake",
        )
        return "real" if answer == "1" else "fake"
    if value in {"real", "1", "true", "on", "yes", "y"}:
        return "real"
    if value in {"fake", "0", "false", "off", "no", "n"}:
        return "fake"
    raise ValueError(f"不支持的 robot_mode: {raw_value}")


def _resolve_run_mode(raw_value: str) -> str:
    value = raw_value.strip().lower()
    if value in {"sim", "fake", "dry_run", "dry-run", "0", "false", "off"}:
        return "sim"
    if value in {"real", "robot", "1", "true", "on"}:
        return "real"
    raise ValueError(f"不支持的 run_mode: {raw_value}")


def _resolve_grasp_mode(raw_value: str) -> tuple[str, float]:
    value = raw_value.strip().lower()
    if value not in GRASP_TARGET_ABOVE_OFFSETS_M:
        raise ValueError("grasp_mode must be 'fake' or 'real'")
    return value, GRASP_TARGET_ABOVE_OFFSETS_M[value]


def _resolve_preview_mode(raw_value: str) -> tuple[str, str]:
    value = raw_value.strip().lower()
    if value in {"none", "off", "false", "0", "no", "n", ""}:
        return "false", "false"
    if value in {"all", "on", "true", "1", "yes", "y"}:
        return "true", "true"
    if value in {"camera", "cam", "yolo"}:
        return "false", "true"
    if value in {"robot", "rviz", "arm"}:
        return "true", "false"
    raise ValueError("preview must be one of: none, all, camera, robot")


def _resolve_preview_toggle(raw_value: str, label: str) -> str:
    value = raw_value.strip().lower()
    if value == "auto":
        return "auto"
    if value in {"ask", ""}:
        answer = _read_choice(
            f"{label}: 输入 1 开启，10 秒内无输入默认关闭: ",
            timeout_sec=10,
            default_value="false",
        )
        return "true" if answer == "1" else "false"
    if value in {"true", "1", "on", "yes", "y"}:
        return "true"
    if value in {"false", "0", "off", "no", "n"}:
        return "false"
    raise ValueError(f"不支持的 {label} 参数值: {raw_value}")


def _resolve_bool(raw_value: str, label: str) -> str:
    value = raw_value.strip().lower()
    if value in {"true", "1", "on", "yes", "y"}:
        return "true"
    if value in {"false", "0", "off", "no", "n", ""}:
        return "false"
    raise ValueError(f"不支持的 {label} 参数值: {raw_value}")


def _resolve_arm_mode(raw_value: str) -> str:
    value = raw_value.strip().lower()
    if value in {"dry", "sim", "real"}:
        return value
    raise ValueError(f"不支持的 arm_mode: {raw_value}，仅支持 dry|sim|real")


def _launch_setup(context, *args, **kwargs):
    run_mode = _resolve_run_mode(LaunchConfiguration("run_mode").perform(context))
    _, grasp_target_above_offset_m = _resolve_grasp_mode(
        LaunchConfiguration("grasp_mode").perform(context)
    )
    preview_robot, preview_camera = _resolve_preview_mode(
        LaunchConfiguration("preview").perform(context)
    )

    enable_aubo_driver = _resolve_bool(
        LaunchConfiguration("enable_aubo_driver").perform(context),
        "是否启用 AUBO ROS2 驱动",
    )
    enable_yolo = _resolve_bool(
        LaunchConfiguration("enable_yolo").perform(context),
        "是否启用 YOLO 视觉节点",
    )
    enable_readonly_state = _resolve_bool(
        LaunchConfiguration("enable_readonly_state").perform(context),
        "是否启用 AUBO 只读关节状态发布",
    )
    raw_launch_rviz = _resolve_auto_bool(
        LaunchConfiguration("launch_rviz").perform(context),
        "是否启动 RViz",
    )
    enable_v2b = _resolve_bool(
        LaunchConfiguration("enable_v2b").perform(context),
        "是否启用视觉坐标转换节点",
    )
    enable_arm = _resolve_bool(
        LaunchConfiguration("enable_arm").perform(context),
        "是否启用 arm_executor",
    )
    enable_gripper = _resolve_bool(
        LaunchConfiguration("enable_gripper").perform(context),
        "是否启用 gripper_controller",
    )
    enable_decision = _resolve_bool(
        LaunchConfiguration("enable_decision").perform(context),
        "是否启用 sorting_decision_node",
    )
    arm_mode = _resolve_arm_mode(LaunchConfiguration("arm_mode").perform(context))
    arm_dry_run_value = True if arm_mode == "dry" else False
    raw_robot_preview = LaunchConfiguration("robot_preview").perform(context)
    raw_camera_preview = LaunchConfiguration("camera_preview").perform(context)
    robot_preview_override = _resolve_preview_toggle(
        raw_robot_preview,
        "是否打开机械臂预览(RViz)",
    )
    camera_preview_override = _resolve_preview_toggle(
        raw_camera_preview,
        "是否打开相机识别预览",
    )
    robot_preview = (
        preview_robot if robot_preview_override == "auto" else robot_preview_override
    )
    camera_preview = (
        preview_camera if camera_preview_override == "auto" else camera_preview_override
    )
    launch_rviz = robot_preview if raw_launch_rviz == "auto" else raw_launch_rviz
    robot_visual = (
        "true" if robot_preview == "true" or launch_rviz == "true" else "false"
    )
    enable_readonly_state = (
        (
            "true"
            if robot_visual == "true" and executor_dry_run == "false"
            else "false"
        )
        if raw_enable_readonly_state == "auto"
        else raw_enable_readonly_state
    )

    if enable_aubo_driver == "true":
        raw_robot_mode = LaunchConfiguration("robot_mode").perform(context)
        robot_mode = (
            ("real" if run_mode == "real" else "fake")
            if raw_robot_mode.strip().lower() == "auto"
            else _resolve_robot_mode(raw_robot_mode)
        )
    else:
        robot_mode = "fake"
    if enable_yolo != "true":
        camera_preview = "false"
        if preview_camera == "true" or camera_preview_override == "true":
            print("[system.launch] enable_yolo=false，忽略 camera_preview:=true。")

    aubo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("aubo_ros2_driver"),
                "launch",
                "aubo_control.launch.py",
            ]),
        ]),
        launch_arguments={
            "aubo_type": LaunchConfiguration("aubo_type"),
            "robot_ip": LaunchConfiguration("robot_ip"),
            "rpc_port": LaunchConfiguration("rpc_port"),
            "rtde_port": LaunchConfiguration("rtde_port"),
            "username": LaunchConfiguration("username"),
            "password": LaunchConfiguration("password"),
            "initial_joint_controller": LaunchConfiguration("initial_joint_controller"),
            "use_fake_hardware": "false" if robot_mode == "real" else "true",
            "launch_rviz": "false",
        }.items(),
    )

    yolo_node = Node(
        package="yolo_coordinate_publisher",
        executable="yolo_node",
        name="yolo_vision_node",
        output="screen",
        parameters=[{
            "config_path": LaunchConfiguration("config_path"),
            "model_path": LaunchConfiguration("model_path"),
            "output_dir": LaunchConfiguration("output_dir"),
            "topic_name": LaunchConfiguration("topic_name"),
            "timer_period": LaunchConfiguration("timer_period"),
            "conf_threshold": LaunchConfiguration("conf_threshold"),
            "yolo_verbose": LaunchConfiguration("yolo_verbose"),
            "preview_mode": "on" if camera_preview == "true" else "off",
        }],
    )

    vision_to_base_node = Node(
        package="vision_coordinate_transformer",
        executable="vision_to_base_node",
        name="vision_to_base_node",
        output="screen",
        parameters=[{
            "input_topic": LaunchConfiguration("topic_name"),
            "output_topic": "/vision/targets_base",
            "handeye_path": "/home/lee/Desktop/Workspace/ros-yolo-sorting-system/eye_in_hand/output/handeye_result.json",
            "base_frame": "base_link",
            "tcp_frame": "tool_tip_link",
        }],
    )

    arm_executor_node = Node(
        package="arm_executor",
        executable="aubo_arm_executor_node",
        name="aubo_arm_executor_node",
        output="screen",
        parameters=[{
            "aubo_config_path": LaunchConfiguration("executor_config_path"),
            "dry_run": arm_dry_run_value,
        }],
    )

    gripper_controller_node = Node(
        package="gripper_controller",
        executable="aubo_gripper_service_node",
        name="aubo_gripper_service_node",
        output="screen",
        parameters=[{
            "aubo_config_path": LaunchConfiguration("executor_config_path"),
            "gripper_config_path": LaunchConfiguration("gripper_config_path"),
        }],
    )

    sorting_decision_node = Node(
        package="sorting_decision",
        executable="sorting_decision_node",
        name="sorting_decision_node",
        output="screen",
        parameters=[{
            "config_path": LaunchConfiguration("decision_config"),
        }],
    )

    readonly_robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([
                FindPackageShare("aubo_description"),
                "urdf",
                "xacro",
                "inc",
                "aubo.xacro",
            ]),
            " ",
            "robot_model:=",
            LaunchConfiguration("aubo_type"),
            " ",
            "transmission_hw_interface:=hardware_interface/PositionJointInterface",
        ]
    )
    readonly_robot_description = {
        "robot_description": readonly_robot_description_content,
    }

    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base_link"],
    )

    readonly_robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[readonly_robot_description],
    )

    readonly_joint_state_node = Node(
        package="sorting_executor",
        executable="aubo_joint_state_publisher_node",
        name="aubo_joint_state_publisher_node",
        output="screen",
        parameters=[{
            "aubo_config_path": LaunchConfiguration("executor_config_path"),
            "publish_hz": LaunchConfiguration("readonly_state_publish_hz"),
        }],
    )

    readonly_rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=[
            "-d",
            PathJoinSubstitution([
                FindPackageShare("aubo_description"),
                "rviz",
                "view_robot.rviz",
            ]),
        ],
        parameters=[readonly_robot_description],
    )

    actions = []

    if enable_aubo_driver == "true":
        actions.append(aubo_launch)
        if enable_readonly_state == "true":
            print(
                "[system.launch] enable_aubo_driver=true，忽略 enable_readonly_state:=true，"
                "避免重复发布 /joint_states。"
            )

    if enable_aubo_driver == "false" and enable_readonly_state == "true":
        actions.append(static_tf_node)
        actions.append(readonly_robot_state_publisher_node)
        actions.append(readonly_joint_state_node)

    if enable_yolo == "true":
        actions.append(yolo_node)

    has_tf_source = (enable_aubo_driver == "true") or (enable_readonly_state == "true")
    if enable_v2b == "true":
        if enable_yolo == "false":
            print("[system.launch] enable_v2b=true，但 enable_yolo=false，跳过 vision_to_base_node。")
        elif not has_tf_source:
            print("[system.launch] enable_v2b=true，但没有 TF 来源，跳过 vision_to_base_node。")
        else:
            actions.append(vision_to_base_node)

    if enable_arm == "true":
        if arm_mode == "dry":
            print("[system.launch] arm_mode=dry：机械臂执行层干跑，不调用 SDK。")
        elif arm_mode == "sim":
            print("[system.launch] arm_mode=sim：机械臂执行层调用 SDK，请确认 AUBO 处于仿真模式。")
        else:
            print("[system.launch] arm_mode=real：机械臂执行层调用 SDK，请确认真实机械臂环境安全。")
        actions.append(arm_executor_node)

    if enable_gripper == "true":
        actions.append(gripper_controller_node)

    if enable_decision == "true":
        actions.append(sorting_decision_node)

    if enable_aubo_driver == "false" and launch_rviz == "true":
        actions.append(readonly_rviz_node)

    if enable_aubo_driver == "true" and launch_rviz == "true":
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=[
                    "-d",
                    PathJoinSubstitution([
                        FindPackageShare("aubo_description"),
                        "rviz",
                        "view_robot.rviz",
                    ]),
                ],
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "run_mode",
            default_value="sim",
            description="sim|real. 默认 sim：执行层 dry-run，不控制真实机械臂。",
        ),
        DeclareLaunchArgument(
            "preview",
            default_value="none",
            description="none|all|camera|robot. 合并控制相机预览和 RViz。",
        ),
        DeclareLaunchArgument(
            "grasp_mode",
            default_value="fake",
            description="fake=目标上方10cm，real=目标上方5cm。",
        ),
        DeclareLaunchArgument(
            "robot_mode",
            default_value="fake",
            description="ask|real|fake. 默认 fake。",
        ),
        DeclareLaunchArgument(
            "robot_preview",
            default_value="false",
            description="ask|true|false. 控制是否打开机械臂 RViz 预览。",
        ),
        DeclareLaunchArgument(
            "camera_preview",
            default_value="off",
            description="ask|true|false. 控制是否打开相机识别预览。",
        ),
        DeclareLaunchArgument("enable_aubo_driver", default_value="false"),
        DeclareLaunchArgument("enable_yolo", default_value="true"),
        DeclareLaunchArgument("enable_readonly_state", default_value="true"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        DeclareLaunchArgument("enable_v2b", default_value="true"),
        DeclareLaunchArgument("enable_arm", default_value="true"),
        DeclareLaunchArgument(
            "arm_mode",
            default_value="dry",
            description="dry|sim|real. dry=只打印不调用SDK，sim=SDK仿真运动，real=真实机械臂运动。",
        ),
        DeclareLaunchArgument("enable_gripper", default_value="true"),
        DeclareLaunchArgument("enable_decision", default_value="true"),
        DeclareLaunchArgument(
            "decision_config",
            default_value="sorting_decision/config/sorting_task.yaml",
        ),
        DeclareLaunchArgument(
            "gripper_config_path",
            default_value="gripper_controller/config/gripper_config.yaml",
        ),
        DeclareLaunchArgument("aubo_type", default_value="aubo_i10H"),
        DeclareLaunchArgument("robot_ip", default_value="192.168.31.200"),
        DeclareLaunchArgument("rpc_port", default_value="30004"),
        DeclareLaunchArgument("rtde_port", default_value="30010"),
        DeclareLaunchArgument("username", default_value="aubo"),
        DeclareLaunchArgument("password", default_value="123456"),
        DeclareLaunchArgument(
            "initial_joint_controller",
            default_value="joint_trajectory_controller",
        ),
        DeclareLaunchArgument("config_path", default_value="camera/camera_config.json"),
        DeclareLaunchArgument("model_path", default_value="yolo/model/yolo11s-seg.pt"),
        DeclareLaunchArgument("output_dir", default_value=""),
        DeclareLaunchArgument("topic_name", default_value="/vision/detections"),
        DeclareLaunchArgument("timer_period", default_value="0.2"),
        DeclareLaunchArgument("conf_threshold", default_value="0.7"),
        DeclareLaunchArgument("yolo_verbose", default_value="false"),
        DeclareLaunchArgument("readonly_state_publish_hz", default_value="10.0"),
        DeclareLaunchArgument(
            "executor_config_path",
            default_value="aubo/control/aubo_config.json",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
