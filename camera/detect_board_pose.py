#!/usr/bin/env python3
"""实时检测标定板位姿并保存结果。

功能：
1. 实时显示解算结果可视化（每帧解算）
2. 按 s：只保存数据（TXT记录）
3. 按 p：保存数据（TXT记录）+ 保存解算结果PNG
3. 按 d：删除上次记录
4. 按 q：退出程序
"""

from __future__ import annotations

import json
import logging
import numpy as np
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
from camera_controller import MechEyeController, load_config
from numpy.typing import NDArray


SimpleBlobDetector_Params = getattr(cv2, "SimpleBlobDetector_Params")
SimpleBlobDetector_create = getattr(cv2, "SimpleBlobDetector_create")
solvePnP = getattr(cv2, "solvePnP")
SOLVEPNP_EPNP = getattr(cv2, "SOLVEPNP_EPNP")


DEFAULT_LOG_FORMAT = "%(asctime)s | %(levelname).1s | %(message)s"


def _build_logger(name: str = "BoardPoseDetector", level: str = "INFO") -> logging.Logger:
    logger = logging.getLogger(name)
    if not logger.handlers:
        handler = logging.StreamHandler()
        handler.setFormatter(logging.Formatter(DEFAULT_LOG_FORMAT))
        logger.addHandler(handler)
    logger.setLevel(getattr(logging, level.upper(), logging.INFO))
    logger.propagate = False
    return logger


class BoardPoseDetector:
    """实时检测标定板位姿。"""

    def __init__(self, camera_config_path: str | Path, board_config: dict[str, Any]) -> None:
        self.camera_config = load_config(camera_config_path)
        self.board_config = board_config
        self.camera_controller = MechEyeController(
            log_level=board_config.get("runtime", {}).get("log_level", "INFO")
        )
        self.logger = _build_logger(level=board_config.get("runtime", {}).get("log_level", "INFO"))

        # 位姿检测状态
        self.session_file_path: Path | None = None
        self.records: list[dict[str, Any]] = []
        self.sample_count = 0
        self.object_points: NDArray[np.float32] = np.empty((0, 3), dtype=np.float32)
        self.pattern_type = str(self.board_config.get("board", {}).get("pattern_type", "asymmetric")).lower()
        self.base_rows = int(self.board_config.get("board", {}).get("rows", 5))
        self.base_cols = int(self.board_config.get("board", {}).get("cols", 4))
        self.base_spacing = float(self.board_config.get("board", {}).get("spacing_mm", 25.0))

        # 真实物理间距（单位 mm）：
        # - row_spacing_mm: 相邻两行圆心的竖直距离
        # - col_spacing_mm: 同一行相邻两圆心的水平距离
        # 兼容旧配置：缺省时退回 spacing_mm（asymmetric 下默认水平距离为 2*spacing_mm）。
        self.row_spacing_mm = float(self.board_config.get("board", {}).get("row_spacing_mm", self.base_spacing))
        default_col_spacing = self.base_spacing if self.pattern_type == "symmetric" else self.base_spacing * 2.0
        self.col_spacing_mm = float(self.board_config.get("board", {}).get("col_spacing_mm", default_col_spacing))

        # 先用配置尺寸，再自动尝试转置尺寸，解决 4x5 / 5x4 方向定义差异。
        self.pattern_candidates: list[tuple[int, int]] = [(self.base_cols, self.base_rows)]
        if self.base_cols != self.base_rows:
            self.pattern_candidates.append((self.base_rows, self.base_cols))

        # 从相机配置读取内参
        intrinsics = self.camera_config.get("intrinsics", {})
        fx = intrinsics.get("fx", 1806.48)
        fy = intrinsics.get("fy", 1806.62)
        cx = intrinsics.get("cx", 636.18)
        cy = intrinsics.get("cy", 498.82)
        distortion = intrinsics.get("distortion", [0.0, 0.0, 0.0, 0.0, 0.0])

        self.camera_matrix = np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0]
        ], dtype=np.float32)

        self.dist_coeffs = np.array(distortion[:5], dtype=np.float32)

        self.logger.info("相机内参加载成功 fx=%.2f fy=%.2f cx=%.2f cy=%.2f", fx, fy, cx, cy)

        self._output_dir: Path | None = None
        self._blob_detector = self._create_white_blob_detector()
        self._last_result: dict[str, Any] | None = None
        self._last_vis_bgr: NDArray[np.uint8] | None = None

        # 生成标定板的物理坐标（单位：mm）
        self._generate_board_object_points()

    def _resolve_output_dir(self) -> Path:
        if self._output_dir is not None:
            return self._output_dir

        output_dir = Path(self.board_config.get("paths", {}).get("output_dir", "output"))
        if not output_dir.is_absolute():
            output_dir = Path.cwd() / output_dir
        output_dir.mkdir(parents=True, exist_ok=True)
        self._output_dir = output_dir
        return output_dir

    def _create_white_blob_detector(self) -> Any:
        params = SimpleBlobDetector_Params()
        blob_cfg = self.board_config.get("detection", {}).get("blob_detector_params", {})

        params.minThreshold = float(blob_cfg.get("minThreshold", 10.0))
        params.maxThreshold = float(blob_cfg.get("maxThreshold", 220.0))

        params.filterByColor = True
        params.blobColor = 255

        params.filterByArea = True
        params.minArea = float(blob_cfg.get("minArea", 50))
        params.maxArea = float(blob_cfg.get("maxArea", 20000))

        params.filterByCircularity = True
        params.minCircularity = float(blob_cfg.get("minCircularity", 0.7))

        params.filterByConvexity = True
        params.minConvexity = float(blob_cfg.get("minConvexity", 0.7))

        params.filterByInertia = True
        params.minInertiaRatio = float(blob_cfg.get("minInertiaRatio", 0.2))

        return SimpleBlobDetector_create(params)

    def _build_object_points(
        self,
        cols: int,
        rows: int,
        spacing: float,
        pattern_type: str | None = None,
        row_spacing_mm: float | None = None,
        col_spacing_mm: float | None = None,
    ) -> NDArray[np.float32]:
        """按给定行列构建对象点，保证与 findCirclesGrid 返回顺序一致。

        约定：
        - symmetric: row/col 间距分别为 row_spacing_mm / col_spacing_mm
        - asymmetric: col_spacing_mm 表示同一行相邻两圆心的水平距离，因此 x_step = col_spacing_mm / 2
          （兼容旧配置：若未提供 col_spacing_mm，则使用 spacing 作为 x_step，即水平距离=2*spacing）。
        """
        effective_type = (pattern_type or self.pattern_type).lower()

        rs = float(row_spacing_mm) if row_spacing_mm is not None else float(spacing)
        cs = float(col_spacing_mm) if col_spacing_mm is not None else float(spacing)

        board_points: list[list[float]] = []
        if effective_type == "asymmetric":
            x_step = (cs / 2.0) if col_spacing_mm is not None else float(spacing)
            y_step = rs
            for row_index in range(rows):
                for col_index in range(cols):
                    x = (2 * col_index + row_index % 2) * x_step
                    y = row_index * y_step
                    board_points.append([x, y, 0.0])
        else:
            x_step = cs
            y_step = rs
            for row_index in range(rows):
                for col_index in range(cols):
                    x = col_index * x_step
                    y = row_index * y_step
                    board_points.append([x, y, 0.0])

        return np.asarray(board_points, dtype=np.float32)

    def _rmse_reprojection(
        self,
        object_points: NDArray[np.float32],
        image_points: NDArray[np.float32],
        rvec: NDArray[np.float32],
        tvec: NDArray[np.float32],
    ) -> float:
        projected, _ = cv2.projectPoints(object_points, rvec, tvec, self.camera_matrix, self.dist_coeffs)
        projected = projected.reshape(-1, 2)
        diff = projected - image_points.reshape(-1, 2)
        err2 = (diff * diff).sum(axis=1)
        return float(np.sqrt(err2.mean()))

    def _solve_pnp_refined(
        self,
        object_points: NDArray[np.float32],
        image_points: NDArray[np.float32],
    ) -> tuple[bool, NDArray[np.float32] | None, NDArray[np.float32] | None, float | None]:
        # 先用 EPNP 初解，再用 LM 非线性精修以降低 RMSE。
        ok, rvec, tvec = solvePnP(
            object_points,
            image_points,
            self.camera_matrix,
            self.dist_coeffs,
            useExtrinsicGuess=False,
            flags=SOLVEPNP_EPNP,
        )
        if not ok:
            ok, rvec, tvec = solvePnP(
                object_points,
                image_points,
                self.camera_matrix,
                self.dist_coeffs,
                useExtrinsicGuess=False,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )
        if not ok:
            return False, None, None, None

        refine = getattr(cv2, "solvePnPRefineLM", None)
        if callable(refine):
            refined: Any = refine(object_points, image_points, self.camera_matrix, self.dist_coeffs, rvec, tvec)
            rvec = refined[0]
            tvec = refined[1]

        rmse = self._rmse_reprojection(object_points, image_points, rvec, tvec)
        return True, rvec, tvec, rmse

    def _generate_board_object_points(self) -> None:
        """生成标定板上圆点的物理坐标。"""
        rows = self.base_rows
        cols = self.base_cols
        spacing = self.base_spacing
        row_spacing = self.row_spacing_mm
        col_spacing = self.col_spacing_mm
        expected_points = int(self.board_config["board"].get("total_points", rows * cols))

        self.object_points = self._build_object_points(
            cols,
            rows,
            spacing,
            pattern_type=self.pattern_type,
            row_spacing_mm=row_spacing,
            col_spacing_mm=col_spacing,
        )
        if self.object_points.shape[0] != expected_points:
            self.logger.warning(
                "标定板点数与配置不一致 expected=%s actual=%s",
                expected_points,
                self.object_points.shape[0],
            )
        self.logger.info(
            "标定板物理坐标已生成 %d x %d (spacing=%.1f mm, row_spacing=%.2f mm, col_spacing=%.2f mm, type=%s)",
            rows,
            cols,
            spacing,
            row_spacing,
            col_spacing,
            self.pattern_type,
        )

    def _ensure_session_file(self) -> None:
        """创建会话文件（首次保存时）。"""
        if self.session_file_path is not None:
            return

        output_dir = self._resolve_output_dir()

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_file_path = output_dir / f"board_pose_{timestamp}.txt"

        # 创建文件头
        header = f"""=============== 标定板位姿检测结果 ===============
会话开始时间: {datetime.now().isoformat()}
标定板规格: {self.board_config['board']['rows']}x{self.board_config['board']['cols']} (间距{self.board_config['board']['spacing_mm']:.1f}mm)
相机内参: fx={self.camera_matrix[0,0]:.2f} fy={self.camera_matrix[1,1]:.2f} cx={self.camera_matrix[0,2]:.2f} cy={self.camera_matrix[1,2]:.2f}
===============================================

"""

        self.session_file_path.write_text(header, encoding="utf-8")
        print(f"✓ 记录文件已创建: {self.session_file_path}")
        self.logger.info("会话文件已创建 路径=%s", self.session_file_path)

    def _build_session_lines(self) -> list[str]:
        """将所有记录重建为文件内容。"""
        lines = []
        lines.append(f"总记录数: {len(self.records)}\n")

        for i, record in enumerate(self.records, start=1):
            lines.append(f"\n[record {i}]")
            lines.append(f"time: {record['timestamp']}")
            lines.append(f"image_size: {record['image_width']} x {record['image_height']}")
            lines.append(f"circles_detected: {record['circle_count']}")
            if record.get("matched_pattern") is not None:
                lines.append(f"matched_pattern: {record.get('matched_pattern')}")
            if record.get("detect_type") is not None:
                lines.append(f"detect_type: {record.get('detect_type')}")
            if record.get("reproj_rmse_px") is not None:
                lines.append(f"reproj_rmse_px: {record.get('reproj_rmse_px')}")

            if record["success"]:
                lines.append(f"rvec: {record['rvec'].tolist()}")
                lines.append(f"tvec: {record['tvec'].tolist()}")
                # 转换为旋转矩阵以供显示
                R, _ = cv2.Rodrigues(record['rvec'])
                lines.append(f"rotation_matrix: {R.tolist()}")
                lines.append(f"tvec_mm: {record['tvec'].flatten().tolist()}")
            else:
                lines.append(f"status: FAILED - {record.get('error_msg', 'Unknown error')}")

            lines.append(f"[end record {i}]\n")

        return lines

    def _detect_pose(self, bgr: NDArray[np.uint8]) -> dict[str, Any]:
        """对单帧图像做圆点检测 + 网格匹配 + 位姿解算（不落盘）。"""
        image_h, image_w = bgr.shape[:2]
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

        detector = self._blob_detector
        keypoints = detector.detect(gray)

        blur_ksize = int(self.board_config.get("detection", {}).get("circle_grid_blur", 7))
        if blur_ksize % 2 == 0:
            blur_ksize += 1
        image_for_grid = cv2.GaussianBlur(gray, (blur_ksize, blur_ksize), 0)

        # 先按配置类型尝试，再fallback另一种，避免改配置导致全失败。
        flag_map = {
            "asymmetric": cv2.CALIB_CB_ASYMMETRIC_GRID,
            "symmetric": cv2.CALIB_CB_SYMMETRIC_GRID,
        }
        configured = "asymmetric" if self.pattern_type == "asymmetric" else "symmetric"
        fallback = "symmetric" if configured == "asymmetric" else "asymmetric"
        detect_type_order = [configured, fallback]

        best: dict[str, Any] | None = None
        best_rmse = float("inf")
        first_grid: dict[str, Any] | None = None

        for detect_type in detect_type_order:
            grid_flag = flag_map[detect_type]
            for candidate in self.pattern_candidates:
                ok, circles = cv2.findCirclesGrid(
                    image_for_grid,
                    candidate,
                    flags=grid_flag + cv2.CALIB_CB_CLUSTERING,
                    blobDetector=detector,
                )
                if not ok or circles is None:
                    continue

                if first_grid is None:
                    first_grid = {
                        "matched_candidate": candidate,
                        "matched_pattern": f"{candidate[0]}x{candidate[1]}",
                        "detect_type": detect_type,
                        "circles": circles,
                    }

                image_points = circles.reshape(-1, 2).astype(np.float32)

                # 为避免“RMSE 很小但尺度错误”，物点模型与 findCirclesGrid 的检测类型绑定。
                # 即 detect_type=asymmetric 就只使用 asymmetric 物点；detect_type=symmetric 同理。
                model_type = detect_type
                object_points = self._build_object_points(
                    candidate[0],
                    candidate[1],
                    self.base_spacing,
                    pattern_type=model_type,
                    row_spacing_mm=self.row_spacing_mm,
                    col_spacing_mm=self.col_spacing_mm,
                )
                success, rvec, tvec, rmse = self._solve_pnp_refined(object_points, image_points)
                if not success or rvec is None or tvec is None or rmse is None:
                    continue
                if rmse < best_rmse:
                    best_rmse = rmse
                    best = {
                        "grid_ok": True,
                        "matched_candidate": candidate,
                        "matched_pattern": f"{candidate[0]}x{candidate[1]}",
                        "detect_type": detect_type,
                        "model_type": model_type,
                        "circles": circles,
                        "image_points": image_points,
                        "object_points": object_points,
                        "solve_ok": True,
                        "rvec": rvec,
                        "tvec": tvec,
                        "reproj_rmse_px": float(rmse),
                    }

        if best is None:
            if first_grid is not None:
                candidate = first_grid["matched_candidate"]
                return {
                    "image_width": image_w,
                    "image_height": image_h,
                    "blob_count": len(keypoints),
                    "keypoints": keypoints,
                    "grid_ok": True,
                    "matched_pattern": first_grid["matched_pattern"],
                    "detect_type": first_grid["detect_type"],
                    "model_type": None,
                    "solve_ok": False,
                    "rvec": None,
                    "tvec": None,
                    "reproj_rmse_px": None,
                    "circles": first_grid["circles"],
                    "pattern_size": candidate,
                    "error_msg": "solvePnP failed",
                }
            return {
                "image_width": image_w,
                "image_height": image_h,
                "blob_count": len(keypoints),
                "keypoints": keypoints,
                "grid_ok": False,
                "matched_pattern": "none",
                "detect_type": None,
                "model_type": None,
                "solve_ok": False,
                "rvec": None,
                "tvec": None,
                "reproj_rmse_px": None,
                "circles": None,
                "pattern_size": None,
                "error_msg": "findCirclesGrid failed",
            }

        candidate = best["matched_candidate"]
        return {
            "image_width": image_w,
            "image_height": image_h,
            "blob_count": len(keypoints),
            "keypoints": keypoints,
            "grid_ok": True,
            "matched_pattern": best["matched_pattern"],
            "detect_type": best["detect_type"],
            "model_type": best["model_type"],
            "solve_ok": True,
            "rvec": best["rvec"],
            "tvec": best["tvec"],
            "reproj_rmse_px": best["reproj_rmse_px"],
            "circles": best["circles"],
            "pattern_size": candidate,
            "error_msg": None,
        }

    def _render_result(self, bgr: NDArray[np.uint8], result: dict[str, Any]) -> NDArray[np.uint8]:
        vis: NDArray[np.uint8] = bgr.copy()

        # draw keypoints
        keypoints = result.get("keypoints") or []
        if keypoints:
            out = vis.copy()
            drawn = cv2.drawKeypoints(
                vis,
                keypoints,
                out,
                color=(0, 255, 0),
                flags=cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS,
            )
            vis = np.asarray(drawn, dtype=np.uint8)

        # draw circles grid
        circles = result.get("circles")
        pattern_size = result.get("pattern_size")
        if result.get("grid_ok") and circles is not None and pattern_size is not None:
            cv2.drawChessboardCorners(vis, pattern_size, circles, True)

        blob_count = int(result.get("blob_count", 0))
        matched_pattern = result.get("matched_pattern")
        solve_ok = bool(result.get("solve_ok"))
        rmse = result.get("reproj_rmse_px")
        status = f"blob={blob_count} grid={matched_pattern} solve={'OK' if solve_ok else 'FAIL'}"
        if rmse is not None:
            status += f" rmse={rmse:.2f}px"

        cv2.putText(vis, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.putText(
            vis,
            "s: save  p: save+png  d: delete  h: help  q/ESC: quit",
            (10, 65),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2,
        )

        return vis

    def _save_current(self, save_png: bool) -> bool:
        """保存当前帧对应的解算结果。s=仅数据，p=数据+png。"""
        if self._last_result is None:
            print("当前没有可保存的解算结果")
            return False

        self._ensure_session_file()
        self.sample_count += 1

        result = self._last_result
        record = {
            "timestamp": datetime.now().isoformat(),
            "image_width": int(result.get("image_width", 0)),
            "image_height": int(result.get("image_height", 0)),
            "circle_count": int(result.get("blob_count", 0)),
            "matched_pattern": result.get("matched_pattern"),
            "detect_type": result.get("detect_type"),
            "success": bool(result.get("solve_ok")),
            "error_msg": result.get("error_msg"),
            "rvec": None,
            "tvec": None,
            "reproj_rmse_px": result.get("reproj_rmse_px"),
        }

        rvec = result.get("rvec")
        tvec = result.get("tvec")
        if record["success"] and rvec is not None and tvec is not None:
            record["rvec"] = np.asarray(rvec).flatten()
            record["tvec"] = np.asarray(tvec).flatten()

        self.records.append(record)
        self._write_session_file()

        if save_png:
            vis = self._last_vis_bgr
            if vis is not None:
                output_dir = self._resolve_output_dir()
                ts = datetime.now().strftime("%Y%m%d_%H%M%S")
                png_path = output_dir / f"board_pose_{ts}_{self.sample_count:04d}_viz.png"
                cv2.imwrite(str(png_path), vis)
                print(f"✓ 可视化已保存: {png_path}")

        if record["success"]:
            print(f"✓ 已储存第{self.sample_count}次")
            return True

        print(f"✗ 第{self.sample_count}次解算失败: {record.get('error_msg')}")
        return False

    def _write_session_file(self) -> None:
        """将记录写入文件。"""
        if self.session_file_path is None:
            return

        lines = self._build_session_lines()
        content = "\n".join(lines)

        # 读取文件头
        all_text = self.session_file_path.read_text(encoding="utf-8")
        header_end = all_text.find("===============================================\n")
        if header_end > 0:
            header = all_text[:header_end + len("===============================================\n")]
        else:
            header = ""

        # 写入文件
        self.session_file_path.write_text(header + content, encoding="utf-8")

    def delete_last_record(self) -> None:
        """删除上次记录。"""
        if not self.records:
            print("当前已无记录")
            return

        deleted = self.records.pop()
        self._write_session_file()
        print(f"✓ 已删除第{len(self.records) + 1}次记录")
        self.logger.info("已删除第%d次记录", len(self.records) + 1)

    def preview_and_detect(self) -> bool:
        """实时预览并支持检测。"""
        if not self.camera_controller.connect_from_config(self.camera_config):
            print("❌ 相机连接失败")
            return False

        print(f"✓ 相机连接成功: {self.camera_controller.connected_ip}")
        print("\n实时预览中...")
        print("命令: s=保存数据  p=保存数据+png  d=删除上次  h=帮助  q=退出\n")

        window_name = "Board Pose Detector"
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)

        try:
            from mecheye.area_scan_3d_camera import Frame2D
            frame_2d = Frame2D()

            while True:
                status = self.camera_controller.camera.capture_2d(frame_2d)
                if not self.camera_controller._status_ok(status):
                    self.logger.error("采集失败")
                    return False

                rgb = frame_2d.get_color_image().data()
                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

                # 每帧解算并显示解算结果可视化
                result = self._detect_pose(bgr)
                vis = self._render_result(bgr, result)
                self._last_result = result
                self._last_vis_bgr = vis
                cv2.imshow(window_name, vis)

                key = cv2.waitKey(1) & 0xFF
                if key == ord("s"):
                    self._save_current(save_png=False)
                elif key == ord("p") or key == ord("P"):
                    self._save_current(save_png=True)
                elif key == ord("d"):
                    self.delete_last_record()
                elif key == ord("h"):
                    self._print_help()
                elif key == ord("q") or key == 27:
                    self.logger.info("退出预览")
                    break

        finally:
            try:
                cv2.destroyWindow(window_name)
            except Exception:
                pass
            try:
                cv2.destroyAllWindows()
                cv2.waitKey(1)
                cv2.waitKey(1)
            except Exception:
                pass
            if self.camera_controller.connected_ip is not None:
                self.camera_controller.disconnect()

        return True

    @staticmethod
    def _print_help() -> None:
        """打印帮助信息。"""
        help_text = """
======== 命令帮助 ========
s  - 保存当前帧解算数据（TXT）
p  - 保存当前帧解算数据（TXT）并保存可视化PNG
d  - 删除上次的检测结果（可连续删除）
h  - 显示此帮助信息
q  - 退出程序 (ESC也可以)
=========================
"""
        print(help_text)


def main() -> int:
    board_config_path = Path(__file__).resolve().parent / "board_detect_config.json"
    if not board_config_path.exists():
        print(f"❌ 配置文件不存在: {board_config_path}")
        return 1

    board_config = load_config(board_config_path)
    camera_config_path = Path(__file__).resolve().parent / board_config["camera_config"]
    if not camera_config_path.exists():
        print(f"❌ 相机配置文件不存在: {camera_config_path}")
        return 2

    detector = BoardPoseDetector(camera_config_path, board_config)

    try:
        success = detector.preview_and_detect()
        return 0 if success else 3
    except KeyboardInterrupt:
        print("\n" + "=" * 40)
        print("✓ 程序已正常退出")
        return 0
    except Exception as exc:
        print(f"\n❌ 发生错误: {exc}")
        import traceback
        traceback.print_exc()
        return 4


if __name__ == "__main__":
    raise SystemExit(main())
