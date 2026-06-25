from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from vision_interfaces.msg import Detection3DArray, TargetBase, TargetBaseArray


DEFAULT_HANDEYE_PATH = (
    "/home/lee/Desktop/Workspace/ros-yolo-sorting-system/eye_in_hand/output/handeye_result.json"
)


def _quat_to_rot_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """将四元数转换为 3x3 旋转矩阵。"""
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=float,
    )


def _transform_to_matrix(tf_msg: TransformStamped) -> np.ndarray:
    """将 geometry_msgs/TransformStamped 转换为 4x4 齐次矩阵。"""
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    mat = np.eye(4, dtype=float)
    mat[:3, :3] = _quat_to_rot_matrix(q.x, q.y, q.z, q.w)
    mat[:3, 3] = np.array([t.x, t.y, t.z], dtype=float)
    return mat


class VisionToBaseNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_to_base_node")

        # 参数声明
        self.input_topic = str(self.declare_parameter("input_topic", "/vision/detections").value)
        self.output_topic = str(self.declare_parameter("output_topic", "/vision/targets_base").value)
        self.handeye_path = str(self.declare_parameter("handeye_path", DEFAULT_HANDEYE_PATH).value)
        self.base_frame = str(self.declare_parameter("base_frame", "base_link").value)
        self.tcp_frame = str(self.declare_parameter("tcp_frame", "tool_tip_link").value)

        # 启动阶段强约束加载手眼矩阵，失败直接报错退出
        self.t_tcp_camera = self._load_t_tcp_camera(self.handeye_path)

        # TF 监听
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 通信接口
        self.publisher = self.create_publisher(TargetBaseArray, self.output_topic, 10)
        self.subscription = self.create_subscription(
            Detection3DArray,
            self.input_topic,
            self._on_detections,
            10,
        )

        self.get_logger().info(
            f"vision_to_base_node 已启动: in={self.input_topic}, out={self.output_topic}, "
            f"base={self.base_frame}, tcp={self.tcp_frame}"
        )

    def _load_t_tcp_camera(self, handeye_path: str) -> np.ndarray:
        path = Path(handeye_path).expanduser()
        if not path.exists():
            raise RuntimeError(f"handeye 文件不存在: {path}")

        with path.open("r", encoding="utf-8") as f:
            data: dict[str, Any] = json.load(f)

        matrix = data.get("T_cam2gripper", {}).get("matrix_4x4")
        if matrix is None:
            raise RuntimeError("handeye JSON 缺少 T_cam2gripper.matrix_4x4")

        mat = np.asarray(matrix, dtype=float)
        if mat.shape != (4, 4):
            raise RuntimeError(f"手眼矩阵维度错误，期望 (4,4)，实际 {mat.shape}")
        return mat

    def _on_detections(self, msg: Detection3DArray) -> None:
        # 查询当前时刻 T_base_tcp，若失败则跳过本帧
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.tcp_frame,
                Time(),
            )
        except TransformException as exc:
            self.get_logger().warning(
                f"TF 查询失败，跳过本帧: {self.base_frame} <- {self.tcp_frame}, reason={exc}"
            )
            return

        t_base_tcp = _transform_to_matrix(tf_msg)

        out_msg = TargetBaseArray()
        out_msg.header.stamp = msg.header.stamp
        out_msg.header.frame_id = self.base_frame

        for det in msg.detections:
            p_camera = np.array(
                [
                    float(det.camera_point.x),
                    float(det.camera_point.y),
                    float(det.camera_point.z),
                    1.0,
                ],
                dtype=float,
            )

            # 公式: P_base = T_base_tcp @ T_tcp_camera @ P_camera
            p_base = t_base_tcp @ self.t_tcp_camera @ p_camera

            target = TargetBase()
            target.index = int(det.index)
            target.class_name = str(det.class_name)
            target.confidence = float(det.confidence)
            target.camera_point = Point(
                x=float(det.camera_point.x),
                y=float(det.camera_point.y),
                z=float(det.camera_point.z),
            )
            target.base_point = Point(
                x=float(p_base[0]),
                y=float(p_base[1]),
                z=float(p_base[2]),
            )
            out_msg.targets.append(target)

        self.publisher.publish(out_msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: VisionToBaseNode | None = None
    try:
        node = VisionToBaseNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
