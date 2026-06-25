#!/usr/bin/env python3
"""离线从图片解算标定板位姿（圆点阵）。

目标：摆脱实时采集不稳定因素，离线批处理图片并输出：
- 可视化 PNG（keypoints + findCirclesGrid 匹配结果）
- 结果 TXT（每张图一段记录）

输出策略：只生成 png/txt，不生成 json/log。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np


SimpleBlobDetector_Params = getattr(cv2, "SimpleBlobDetector_Params")
SimpleBlobDetector_create = getattr(cv2, "SimpleBlobDetector_create")


@dataclass(frozen=True)
class BoardSpec:
	pattern_type: str
	rows: int
	cols: int
	spacing_mm: float
	row_spacing_mm: float | None = None
	col_spacing_mm: float | None = None


def _load_json(path: Path) -> dict[str, Any]:
	import json

	return json.loads(path.read_text(encoding="utf-8"))


def _resolve_output_dir(board_cfg: dict[str, Any], repo_root: Path) -> Path:
	output_dir = Path(board_cfg.get("paths", {}).get("output_dir", "output"))
	if not output_dir.is_absolute():
		output_dir = repo_root / output_dir
	output_dir.mkdir(parents=True, exist_ok=True)
	return output_dir


def _load_intrinsics(camera_cfg: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
	intr = camera_cfg.get("intrinsics", {})
	fx = float(intr.get("fx"))
	fy = float(intr.get("fy"))
	cx = float(intr.get("cx"))
	cy = float(intr.get("cy"))
	distortion = intr.get("distortion", [0.0, 0.0, 0.0, 0.0, 0.0])

	camera_matrix = np.array(
		[[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
		dtype=np.float32,
	)
	dist_coeffs = np.asarray(distortion[:5], dtype=np.float32).reshape(-1, 1)
	return camera_matrix, dist_coeffs


def _load_board_spec(board_cfg: dict[str, Any]) -> BoardSpec:
	board = board_cfg.get("board", {})
	pattern_type = str(board.get("pattern_type", "asymmetric")).lower()
	rows = int(board.get("rows", 5))
	cols = int(board.get("cols", 4))
	spacing_mm = float(board.get("spacing_mm", 25.0))

	row_spacing_mm = board.get("row_spacing_mm")
	col_spacing_mm = board.get("col_spacing_mm")
	if row_spacing_mm is not None:
		row_spacing_mm = float(row_spacing_mm)
	if col_spacing_mm is not None:
		col_spacing_mm = float(col_spacing_mm)

	# 默认列间距兼容：asymmetric 下旧语义为“水平距离=2*spacing_mm”
	if col_spacing_mm is None and pattern_type == "asymmetric":
		col_spacing_mm = spacing_mm * 2.0

	return BoardSpec(
		pattern_type=pattern_type,
		rows=rows,
		cols=cols,
		spacing_mm=spacing_mm,
		row_spacing_mm=row_spacing_mm,
		col_spacing_mm=col_spacing_mm,
	)


def _pattern_candidates(spec: BoardSpec) -> list[tuple[int, int]]:
	# OpenCV findCirclesGrid 接收 patternSize=(cols, rows)
	candidates = [(spec.cols, spec.rows)]
	if spec.rows != spec.cols:
		candidates.append((spec.rows, spec.cols))
	return candidates


def _build_object_points(
	pattern_type: str,
	cols: int,
	rows: int,
	spacing: float,
	row_spacing_mm: float | None = None,
	col_spacing_mm: float | None = None,
) -> np.ndarray:
	"""构建物点坐标（单位 mm）。

	约定：
	- symmetric: 行/列间距分别为 row_spacing_mm / col_spacing_mm（缺省则回退 spacing）。
	- asymmetric: col_spacing_mm 表示同一行相邻两圆心的水平距离，因此 x_step = col_spacing_mm / 2。
	  兼容旧配置：若未提供 col_spacing_mm，则使用 spacing 作为 x_step（即水平距离=2*spacing）。
	"""
	points: list[list[float]] = []
	
	rs = float(row_spacing_mm) if row_spacing_mm is not None else float(spacing)
	cs = float(col_spacing_mm) if col_spacing_mm is not None else float(spacing)

	if pattern_type == "asymmetric":
		x_step = (cs / 2.0) if col_spacing_mm is not None else float(spacing)
		y_step = rs
		# 与 OpenCV CALIB_CB_ASYMMETRIC_GRID 的常用物点顺序一致
		for row_index in range(rows):
			for col_index in range(cols):
				x = (2 * col_index + row_index % 2) * x_step
				y = row_index * y_step
				points.append([x, y, 0.0])
	else:
		x_step = cs
		y_step = rs
		for row_index in range(rows):
			for col_index in range(cols):
				x = col_index * x_step
				y = row_index * y_step
				points.append([x, y, 0.0])

	return np.asarray(points, dtype=np.float32)


def _create_white_blob_detector(board_cfg: dict[str, Any]) -> cv2.SimpleBlobDetector:
	params = SimpleBlobDetector_Params()
	blob_cfg = board_cfg.get("detection", {}).get("blob_detector_params", {})

	params.minThreshold = float(blob_cfg.get("minThreshold", 20.0))
	params.maxThreshold = float(blob_cfg.get("maxThreshold", 220.0))

	params.filterByColor = True
	params.blobColor = 255

	params.filterByArea = True
	params.minArea = float(blob_cfg.get("minArea", 80))
	params.maxArea = float(blob_cfg.get("maxArea", 20000))

	params.filterByCircularity = True
	params.minCircularity = float(blob_cfg.get("minCircularity", 0.7))

	params.filterByConvexity = True
	params.minConvexity = float(blob_cfg.get("minConvexity", 0.7))

	params.filterByInertia = True
	params.minInertiaRatio = float(blob_cfg.get("minInertiaRatio", 0.2))

	return SimpleBlobDetector_create(params)


def _rmse_reprojection(
	object_points: np.ndarray,
	image_points: np.ndarray,
	rvec: np.ndarray,
	tvec: np.ndarray,
	camera_matrix: np.ndarray,
	dist_coeffs: np.ndarray,
) -> float:
	projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, dist_coeffs)
	projected = projected.reshape(-1, 2)
	diff = projected - image_points.reshape(-1, 2)
	err2 = (diff * diff).sum(axis=1)
	return float(np.sqrt(err2.mean()))


def _solve_pnp_with_rmse(
	object_points: np.ndarray,
	image_points: np.ndarray,
	camera_matrix: np.ndarray,
	dist_coeffs: np.ndarray,
) -> tuple[bool, np.ndarray | None, np.ndarray | None, float | None]:
	ok, rvec, tvec = cv2.solvePnP(
		object_points,
		image_points,
		camera_matrix,
		dist_coeffs,
		flags=cv2.SOLVEPNP_EPNP,
	)
	if not ok:
		ok, rvec, tvec = cv2.solvePnP(
			object_points,
			image_points,
			camera_matrix,
			dist_coeffs,
			flags=cv2.SOLVEPNP_ITERATIVE,
		)
	if not ok:
		return False, None, None, None

	# 非线性精修：显著降低重投影误差（若 OpenCV 构建支持）。
	refine = getattr(cv2, "solvePnPRefineLM", None)
	if callable(refine):
		refined: Any = refine(object_points, image_points, camera_matrix, dist_coeffs, rvec, tvec)
		rvec = refined[0]
		tvec = refined[1]
	rmse = _rmse_reprojection(object_points, image_points, rvec, tvec, camera_matrix, dist_coeffs)
	return True, rvec, tvec, rmse


def _detect_one(
	bgr: np.ndarray,
	board_cfg: dict[str, Any],
	spec: BoardSpec,
	camera_matrix: np.ndarray,
	dist_coeffs: np.ndarray,
) -> dict[str, Any]:
	gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
	detector = _create_white_blob_detector(board_cfg)
	keypoints = detector.detect(gray)

	blur_ksize = int(board_cfg.get("detection", {}).get("circle_grid_blur", 7))
	if blur_ksize % 2 == 0:
		blur_ksize += 1
	image_for_grid = cv2.GaussianBlur(gray, (blur_ksize, blur_ksize), 0)

	# 同时尝试 SYMMETRIC / ASYMMETRIC 两种检测方式，避免“配置改一行就全失败”。
	grid_flag_map = {
		"asymmetric": cv2.CALIB_CB_ASYMMETRIC_GRID,
		"symmetric": cv2.CALIB_CB_SYMMETRIC_GRID,
	}
	try_detect_types = [spec.pattern_type]
	other = "symmetric" if spec.pattern_type == "asymmetric" else "asymmetric"
	if other not in try_detect_types:
		try_detect_types.append(other)

	best: dict[str, Any] | None = None
	best_rmse = float("inf")

	for detect_type in try_detect_types:
		grid_flag = grid_flag_map[detect_type]
		for candidate in _pattern_candidates(spec):
			ok, pts = cv2.findCirclesGrid(
				image_for_grid,
				candidate,
				flags=grid_flag + cv2.CALIB_CB_CLUSTERING,
				blobDetector=detector,
			)
			if not ok or pts is None:
				continue

			image_points = pts.reshape(-1, 2).astype(np.float32)

			# 为避免“RMSE 很小但尺度错误”，物点模型与 findCirclesGrid 的检测类型绑定。
			model_type = detect_type
			object_points = _build_object_points(
				model_type,
				candidate[0],
				candidate[1],
				spec.spacing_mm,
				row_spacing_mm=spec.row_spacing_mm,
				col_spacing_mm=spec.col_spacing_mm,
			)
			success, rvec, tvec, rmse = _solve_pnp_with_rmse(
				object_points,
				image_points,
				camera_matrix,
				dist_coeffs,
			)
			if not success or rmse is None:
				continue
			if rmse < best_rmse:
				best_rmse = rmse
				best = {
					"detect_type": detect_type,
					"model_type": model_type,
					"candidate": candidate,
					"circles": pts,
					"rvec": rvec,
					"tvec": tvec,
					"rmse": rmse,
				}

	ret = best is not None
	circles = best["circles"] if best is not None else None
	matched_candidate = best["candidate"] if best is not None else None

	result: dict[str, Any] = {
		"blob_count": len(keypoints),
		"grid_ok": bool(ret),
		"matched_pattern": None,
		"pattern_size": None,
		"detect_type": None,
		"model_type": None,
		"solve_ok": False,
		"rvec": None,
		"tvec": None,
		"reproj_rmse_px": None,
		"keypoints": keypoints,
		"circles": circles,
	}

	if not ret or circles is None or matched_candidate is None:
		result["matched_pattern"] = "none"
		return result

	result["matched_pattern"] = f"{matched_candidate[0]}x{matched_candidate[1]}"
	result["pattern_size"] = matched_candidate
	result["detect_type"] = best["detect_type"] if best is not None else None
	result["model_type"] = best["model_type"] if best is not None else None

	if best is not None:
		result["solve_ok"] = True
		result["rvec"] = best["rvec"].reshape(3, 1)
		result["tvec"] = best["tvec"].reshape(3, 1)
		result["reproj_rmse_px"] = float(best["rmse"])

	return result


def _render_visualization(bgr: np.ndarray, det: dict[str, Any]) -> np.ndarray:
	vis = bgr.copy()

	# draw keypoints
	keypoints = det.get("keypoints") or []
	if keypoints:
		out = vis.copy()
		vis = cv2.drawKeypoints(
			vis,
			keypoints,
			out,
			color=(0, 255, 0),
			flags=cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS,
		)

	# draw circles grid
	circles = det.get("circles")
	pattern_size = det.get("pattern_size")
	if det.get("grid_ok") and circles is not None and pattern_size is not None:
		cv2.drawChessboardCorners(vis, pattern_size, circles, True)

	# overlay status
	blob_count = det.get("blob_count", 0)
	matched = det.get("matched_pattern")
	solve_ok = det.get("solve_ok")
	rmse = det.get("reproj_rmse_px")
	text = f"blob={blob_count} grid={matched} solve={'OK' if solve_ok else 'FAIL'}"
	if rmse is not None:
		text += f" rmse={rmse:.2f}px"
	cv2.putText(vis, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

	return vis


def _iter_images(input_dir: Path) -> list[Path]:
	exts = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}
	images = [p for p in sorted(input_dir.iterdir()) if p.is_file() and p.suffix.lower() in exts]
	return images


def main() -> int:
	repo_root = Path.cwd()
	camera_dir = Path(__file__).resolve().parent

	parser = argparse.ArgumentParser(description="Offline board pose solve from images")
	parser.add_argument(
		"--image",
		type=str,
		default=None,
		help="Single image path (overrides --input-dir)",
	)
	parser.add_argument(
		"--input-dir",
		type=str,
		default=str(camera_dir / "image"),
		help="Directory containing images (default: camera/image)",
	)
	parser.add_argument(
		"--camera-config",
		type=str,
		default=str(camera_dir / "camera_config.json"),
		help="Path to camera_config.json",
	)
	parser.add_argument(
		"--board-config",
		type=str,
		default=str(camera_dir / "board_detect_config.json"),
		help="Path to board_detect_config.json",
	)
	args = parser.parse_args()

	camera_cfg_path = Path(args.camera_config)
	board_cfg_path = Path(args.board_config)
	camera_cfg = _load_json(camera_cfg_path)
	board_cfg = _load_json(board_cfg_path)

	camera_matrix, dist_coeffs = _load_intrinsics(camera_cfg)
	spec = _load_board_spec(board_cfg)
	output_dir = _resolve_output_dir(board_cfg, repo_root)

	timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
	txt_path = output_dir / f"offline_board_pose_{timestamp}.txt"

	if args.image:
		images = [Path(args.image)]
	else:
		input_dir = Path(args.input_dir)
		images = _iter_images(input_dir)
		if not images:
			print(f"❌ 输入目录没有图片: {input_dir}")
			return 2

	lines: list[str] = []
	lines.append("=============== 离线标定板位姿解算结果 ===============")
	lines.append(f"time: {datetime.now().isoformat()}")
	lines.append(f"pattern_type: {spec.pattern_type}")
	lines.append(f"board_size: {spec.rows}x{spec.cols}")
	lines.append(f"spacing_mm: {spec.spacing_mm}")
	lines.append(f"camera_config: {camera_cfg_path}")
	lines.append(f"board_config: {board_cfg_path}")
	lines.append(f"images: {len(images)}")
	lines.append("output: png + txt only (no json/log)")
	lines.append("==================================================")

	ok_count = 0
	for img_path in images:
		bgr = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
		lines.append("")
		lines.append(f"[image] {img_path}")

		if bgr is None:
			lines.append("status: FAILED - imread failed")
			continue

		det = _detect_one(bgr, board_cfg, spec, camera_matrix, dist_coeffs)
		lines.append(f"blob_count: {det['blob_count']}")
		lines.append(f"matched_pattern: {det['matched_pattern']}")
		lines.append(f"detect_type: {det.get('detect_type')}")
		lines.append(f"model_type: {det.get('model_type')}")
		lines.append(f"grid_ok: {det['grid_ok']}")
		lines.append(f"solve_ok: {det['solve_ok']}")
		if det.get("reproj_rmse_px") is not None:
			lines.append(f"reproj_rmse_px: {det['reproj_rmse_px']:.4f}")

		if det["solve_ok"]:
			rvec = det["rvec"]
			tvec = det["tvec"]
			assert rvec is not None and tvec is not None
			lines.append(f"rvec: {rvec.reshape(-1).tolist()}")
			lines.append(f"tvec_mm: {tvec.reshape(-1).tolist()}")
			ok_count += 1
		else:
			if not det["grid_ok"]:
				lines.append("reason: findCirclesGrid failed")
			else:
				lines.append("reason: solvePnP failed")

		vis = _render_visualization(bgr, det)
		png_name = f"offline_{img_path.stem}_{timestamp}.png"
		png_path = output_dir / png_name
		cv2.imwrite(str(png_path), vis)
		lines.append(f"vis_png: {png_path}")

	lines.append("")
	lines.append(f"summary_ok: {ok_count}/{len(images)}")

	txt_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
	print(f"✓ 离线结果已写入: {txt_path}")
	print(f"✓ 成功解算: {ok_count}/{len(images)}")
	return 0


if __name__ == "__main__":
	raise SystemExit(main())
