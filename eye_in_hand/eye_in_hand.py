#!/usr/bin/env python3
"""眼在手上（Eye-in-Hand）手眼标定求解器（AX=XB）。

核心目标：估计相机到末端执行器的刚体变换 T_cam2gripper。
场景假设：相机固定安装在机械臂末端，标定板相对机器人基座静止。
"""

import json
from pathlib import Path
import numpy as np
import cv2
import yaml
from scipy.spatial.transform import Rotation

#from robot_camera_calibration_movel.calibration_utils import load_camera_intrinsics

class EyeInHandCalibrator:
    """眼在手上标定计算器。

    该类通过 OpenCV 的 hand-eye 标定接口求解 AX = XB：
        A: T_gripper2base，末端在基座坐标系中的位姿（来自机器人位姿）
        B: T_board2cam，标定板在相机坐标系中的位姿（来自 calibrateCamera）
        X: T_cam2gripper，相机在末端坐标系中的位姿（待求）

    评估使用的坐标链：board → cam → gripper → base。
    """
    
    METHODS = {
        'TSAI': cv2.CALIB_HAND_EYE_TSAI,
        'PARK': cv2.CALIB_HAND_EYE_PARK,
        'HORAUD': cv2.CALIB_HAND_EYE_HORAUD,
        'ANDREFF': cv2.CALIB_HAND_EYE_ANDREFF,
        'DANIILIDIS': cv2.CALIB_HAND_EYE_DANIILIDIS
    }
    
    def __init__(self, samples_file: str, intrinsics_file: str = 'data/intrinsics/camera_intrinsics.yaml'):
        self.samples_file = Path(samples_file)
        self.camera_matrix, self.dist_coeffs = load_camera_intrinsics(intrinsics_file)
        self.samples = None
        # --- 离群样本剔除参数（默认开启） ---
        # 按比例剔除 3D 一致性误差最大的样本，而不是固定 top-k。
        # 默认比例延续原策略：5/50 = 10%。
        self.prune_enable = True
        self.prune_ratio = 0.20
        self.prune_min_total = 25      # 样本总数至少达到该值时才触发剔除
        self.prune_min_samples = 25    # 剔除后至少保留该数量样本

    
    def load_samples(self):
        """从 JSON 文件读取标定样本。"""
        with open(self.samples_file, 'r') as f:
            self.samples = json.load(f)
    
    @staticmethod
    def build_transform(position: list, quaternion: list) -> np.ndarray:
        """由平移和四元数构造 4x4 齐次变换矩阵。

        Args:
            position: [x, y, z]
            quaternion: [w, x, y, z]（数据中使用标量在前）

        Returns:
            4x4 齐次变换矩阵
        """
        T = np.eye(4)
        # SciPy 使用 [x, y, z, w]，因此需要重排
        quat_scipy = [quaternion[1], quaternion[2], quaternion[3], quaternion[0]]
        T[:3, :3] = Rotation.from_quat(quat_scipy).as_matrix()
        T[:3, 3] = position
        return T
    
    @staticmethod
    def decompose_transform(T: np.ndarray) -> tuple:
        """将 4x4 齐次变换分解为平移与四元数。

        Args:
            T: 4x4 齐次变换矩阵

        Returns:
            (position, quaternion)，其中 quaternion 格式为 [x, y, z, w]
        """
        position = T[:3, 3].tolist()
        R = T[:3, :3]
        
        # 用 SVD 重新正交化，避免数值误差导致旋转矩阵失真
        U, _, Vt = np.linalg.svd(R)
        R_ortho = U @ Vt
        if np.linalg.det(R_ortho) < 0:
            U[:, -1] *= -1
            R_ortho = U @ Vt
        
        quaternion = Rotation.from_matrix(R_ortho).as_quat().tolist()
        return position, quaternion
    
    @staticmethod
    def orthonormalize_rotation(R: np.ndarray) -> np.ndarray:
        """通过 SVD 正交化旋转矩阵，确保其为合法旋转。"""
        U, _, Vt = np.linalg.svd(R)
        R_ortho = U @ Vt
        if np.linalg.det(R_ortho) < 0:
            U[:, -1] *= -1
            R_ortho = U @ Vt
        return R_ortho
    
    def prepare_calibration_data(self) -> tuple:
        """准备 hand-eye 标定输入数据（Eye-in-Hand 配置）。

        关键点：这里不逐帧做 solvePnP，而是调用 calibrateCamera 获取全局优化后的
        每帧 rvec/tvec（即 T_board2cam），通常更稳定。

        Returns:
            (R_gripper2base_list, t_gripper2base_list, rvecs_list, tvecs_list)
            其中 rvecs/tvecs 表示 board->cam 的位姿。
        """
        # 1) 机器人末端位姿：T_gripper2base
        R_gripper2base = []
        t_gripper2base = []
        
        for sample in self.samples:
            # 数据中的 robot_pose 表示末端在基座坐标系下的位姿
            T_gripper2base = self.build_transform(
                sample['robot_pose']['position'],
                sample['robot_pose']['orientation']
            )
            R_gripper2base.append(T_gripper2base[:3, :3])
            t_gripper2base.append(T_gripper2base[:3, 3:4])
        
        # 2) 用 calibrateCamera 获取全局优化后的标定板位姿（T_board2cam）
        obj_points = []
        img_points = []
        
        for sample in self.samples:
            obj_points.append(np.array(sample['object_points_3d'], dtype=np.float32))
            img_points.append(np.array(sample['corner_points_2d'], dtype=np.float32))
        
        # 图像尺寸（当前写死，后续可改为从配置读取）
        image_size = (640, 480)  # TODO: get from config
        
        # 相机标定，返回每帧优化后的 rvec/tvec（board->cam）
        ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
            obj_points, img_points, image_size, None, None
        )
        
        if not ret:
            raise RuntimeError("Camera calibration failed!")
        
        # 输出每帧与整体重投影误差，便于判断数据质量
        print(f"\n{'='*60}")
        print(f"Camera Calibration Reprojection Errors:")
        print(f"{'='*60}")
        total_error = 0
        reprojection_errors = []
        for i in range(len(obj_points)):
            imgpoints2, _ = cv2.projectPoints(
                obj_points[i], rvecs[i], tvecs[i], 
                camera_matrix, dist_coeffs
            )
            error = cv2.norm(img_points[i], imgpoints2.reshape(-1, 2), cv2.NORM_L2) / len(imgpoints2)
            reprojection_errors.append(error)
            total_error += error
            print(f"Sample {i+1:2d}: {error:.4f} pixels")
        
        mean_reproj_error = total_error / len(obj_points)
        std_reproj_error = np.std(reprojection_errors)
        max_reproj_error = max(reprojection_errors)
        min_reproj_error = min(reprojection_errors)
        print(f"{'-'*60}")
        print(f"Mean:   {mean_reproj_error:.4f} pixels")
        print(f"Std:    {std_reproj_error:.4f} pixels")
        print(f"Min:    {min_reproj_error:.4f} pixels")
        print(f"Max:    {max_reproj_error:.4f} pixels")
        print(f"{'='*60}\n")
        
        # 保存供后续分析使用
        self.reprojection_errors = reprojection_errors
        
        return R_gripper2base, t_gripper2base, rvecs, tvecs
    
    def solve(self, method: int = cv2.CALIB_HAND_EYE_TSAI) -> np.ndarray:
        """使用指定算法求解手眼外参。

        输入：
            - R_gripper2base[], t_gripper2base[]：末端在基座系中的位姿序列
            - rvecs[], tvecs[]：标定板在相机系中的位姿序列（board->cam）
        输出：
            - R_cam2gripper, t_cam2gripper：相机在末端系中的位姿

        Args:
            method: OpenCV hand-eye 标定方法

        Returns:
            T_cam2gripper（4x4）
        """
        R_gripper2base, t_gripper2base, rvecs, tvecs = self.prepare_calibration_data()
        
        # 保存每帧 board->cam 位姿，供一致性评估复用
        self.rvecs = rvecs
        self.tvecs = tvecs
        
        # hand-eye 求解：由 (gripper->base, board->cam) 解出 (cam->gripper)
        R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
            R_gripper2base, t_gripper2base,
            rvecs, tvecs,  # T_board2cam from calibrateCamera
            method=method
        )
        
        # 数值稳健性：旋转矩阵正交化
        R_cam2gripper = self.orthonormalize_rotation(R_cam2gripper)
        
        # 组装齐次矩阵
        T_cam2gripper = np.eye(4)
        T_cam2gripper[:3, :3] = R_cam2gripper
        T_cam2gripper[:3, 3] = t_cam2gripper.flatten()
        
        # 直接返回 cam->gripper（不要在此处再求逆）
        return T_cam2gripper
    
    def evaluate_consistency(self, T_cam2gripper: np.ndarray, verbose: bool = False, remove_outliers: bool = False) -> float:
        """按“标定板在基座系中的位置一致性”评估标定结果。

        思路：如果外参准确，不同采样帧下推回到基座系的标定板位置应尽量一致。
        该函数在多个特征点上计算离散程度（单位 mm）。

        评估点：原点、四角点、中心点。
        坐标链：board → cam → gripper → base。

        Args:
            T_cam2gripper: 标定结果（cam->gripper）
            verbose: 是否打印每个特征点的详细统计
            remove_outliers: 是否按帧误差剔除离群样本并返回过滤结果

        Returns:
            当 remove_outliers=False：返回整体平均误差（mm）；
            当 remove_outliers=True：返回 (filtered_samples, new_error)。
        """
        # 由首帧 object points 推断标定板尺寸
        obj_points = np.array(self.samples[0]['object_points_3d'], dtype=np.float32)
        
        # 定义用于一致性评估的特征点（板坐标系下）
        p_origin = np.array([0, 0, 0])
        
        # 估计板四角范围（默认 object points 构成网格）
        x_coords = obj_points[:, 0]
        y_coords = obj_points[:, 1]
        x_min, x_max = x_coords.min(), x_coords.max()
        y_min, y_max = y_coords.min(), y_coords.max()
        
        # 标定板宽高统计
        board_width = x_max - x_min
        board_height = y_max - y_min
        num_points = len(obj_points)
        
        if verbose:
            print(f"\n{'='*70}")
            print(f"Calibration Board Information:")
            print(f"{'='*70}")
            print(f"  Total corner points: {num_points}")
            print(f"  Board width (X):     {board_width * 1000:.2f} mm")
            print(f"  Board height (Y):    {board_height * 1000:.2f} mm")
            print(f"  X range: [{x_min * 1000:.2f}, {x_max * 1000:.2f}] mm")
            print(f"  Y range: [{y_min * 1000:.2f}, {y_max * 1000:.2f}] mm")
            print(f"{'='*70}")
        
        # 评估点：四角 + 中心
        feature_points = {
            'origin': p_origin,
            'corner_1': np.array([x_min, y_min, 0]),
            'corner_2': np.array([x_max, y_min, 0]),
            'corner_3': np.array([x_max, y_max, 0]),
            'corner_4': np.array([x_min, y_max, 0]),
            'center': np.array([(x_min + x_max) / 2, (y_min + y_max) / 2, 0])
        }
        
        # 记录每个特征点在所有样本中的 base 坐标
        feature_positions_in_base = {name: [] for name in feature_points.keys()}
        
        for i, sample in enumerate(self.samples):
            # T_gripper2base：末端在基座系下位姿
            T_gripper2base = self.build_transform(
                sample['robot_pose']['position'],
                sample['robot_pose']['orientation']
            )
            
            # T_board2cam：标定板在相机系下位姿（来自 calibrateCamera）
            rvec = self.rvecs[i]
            tvec = self.tvecs[i]
            R_board2cam, _ = cv2.Rodrigues(rvec)
            
            T_board2cam = np.eye(4)
            T_board2cam[:3, :3] = R_board2cam
            T_board2cam[:3, 3] = tvec.flatten()
            
            # 通过 board→cam→gripper→base 把板点变换到 base
            T_board2base = T_gripper2base @ T_cam2gripper @ T_board2cam
            
            # 每个特征点变换到 base 系
            for name, point in feature_points.items():
                point_homo = np.append(point, 1)  # Convert to homogeneous coordinates
                point_in_base = (T_board2base @ point_homo)[:3]
                feature_positions_in_base[name].append(point_in_base)
        
        # 统计每个特征点在全部样本中的离散误差
        point_errors = {}
        all_errors = []
        
        if verbose:
            print(f"\n{'='*70}")
            print(f"Board Position Consistency Errors (by feature point):")
            print(f"{'='*70}")
        
        for name, positions in feature_positions_in_base.items():
            positions = np.array(positions)
            mean_position = np.mean(positions, axis=0)
            errors = np.linalg.norm(positions - mean_position, axis=1) * 1000  # mm
            mean_error = np.mean(errors)
            std_error = np.std(errors)
            max_error = np.max(errors)
            
            point_errors[name] = {
                'mean': mean_error,
                'std': std_error,
                'max': max_error,
                'errors': errors
            }
            all_errors.extend(errors.tolist())
            
            if verbose:
                # 打印该特征点在板坐标系下的坐标与误差统计
                board_coord = feature_points[name] * 1000  # Convert to mm
                print(f"\n{name:12s}:")
                print(f"  Board coord (mm):      [{board_coord[0]:7.2f}, {board_coord[1]:7.2f}, {board_coord[2]:7.2f}]")
                print(f"  Mean position in base: [{mean_position[0]:8.4f}, {mean_position[1]:8.4f}, {mean_position[2]:8.4f}] m")
                print(f"  Mean error: {mean_error:6.3f} mm")
                print(f"  Std error:  {std_error:6.3f} mm")
                print(f"  Max error:  {max_error:6.3f} mm")
        
        overall_mean_error = np.mean(all_errors)
        overall_std_error = np.std(all_errors)
        overall_max_error = np.max(all_errors)
        
        if verbose:
            print(f"\n{'-'*70}")
            print(f"Overall Statistics:")
            print(f"  Mean error: {overall_mean_error:6.3f} mm")
            print(f"  Std error:  {overall_std_error:6.3f} mm")
            print(f"  Max error:  {overall_max_error:6.3f} mm")
            print(f"{'='*70}\n")
        
        # 保存详细误差，便于外部进一步分析
        self.point_consistency_errors = point_errors
        
        if remove_outliers and getattr(self, 'prune_enable', True):
            n = len(self.samples)
            min_total = int(getattr(self, 'prune_min_total', 25))
            min_keep = int(getattr(self, 'prune_min_samples', 20))
            ratio = float(getattr(self, 'prune_ratio', 0.10))
            if n >= min_total:
                # 按比例剔除最差样本，同时保证至少保留 min_keep 帧
                k = int(np.ceil(n * ratio))
                k = max(1, k)
                k = min(k, max(0, n - min_keep))
                if k > 0:
                    # 每帧误差：该帧所有特征点到其均值位置的平均距离（mm）
                    frame_errors = np.zeros(n, dtype=float)
                    n_features = 0
                    for name, positions in feature_positions_in_base.items():
                        arr = np.asarray(positions, dtype=float)
                        if arr.shape[0] != n or arr.ndim != 2 or arr.shape[1] != 3:
                            continue
                        mean_pos = np.mean(arr, axis=0)
                        frame_errors += np.linalg.norm(arr - mean_pos, axis=1)
                        n_features += 1
                    if n_features > 0:
                        frame_errors = (frame_errors / float(n_features)) * 1000.0
                    else:
                        frame_errors = frame_errors * 1000.0

                    outlier_idx = np.argsort(-frame_errors)[:k]
                    outlier_idx = [int(i) for i in outlier_idx]
                    for idx in outlier_idx:
                        print(f"Removing sample {idx+1}: error = {frame_errors[idx]:.2f} mm")
                    remaining_idx = [i for i in range(n) if i not in outlier_idx]
                    remaining_count = len(remaining_idx)
                    print(f"Removed {len(outlier_idx)} samples ({len(outlier_idx)/n:.1%}), {remaining_count} samples remaining.")

                    # 在过滤后的样本上重新计算整体平均误差（mm）
                    new_all_errors = []
                    for name, positions in feature_positions_in_base.items():
                        positions_arr = np.asarray(positions, dtype=float)[remaining_idx]
                        if positions_arr.size == 0:
                            continue
                        mean_pos = np.mean(positions_arr, axis=0)
                        errors_feat = np.linalg.norm(positions_arr - mean_pos, axis=1) * 1000.0
                        new_all_errors.extend(errors_feat.tolist())
                    new_error = float(np.mean(new_all_errors)) if new_all_errors else 0.0
                    print(f"New overall mean error after removal: {new_error:.3f} mm")
                    filtered_samples = [self.samples[i] for i in remaining_idx]
                    return filtered_samples, new_error
            return self.samples, overall_mean_error
        return overall_mean_error
    
    def calibrate_all_methods(self) -> tuple:
        """遍历所有 hand-eye 方法，返回误差最小的结果。

        Returns:
            (T_cam2gripper, best_method_name, position_error_mm)
        """
        results = {}
        
        print(f"\n{'='*70}")
        print(f"Evaluating all calibration methods:")
        print(f"{'='*70}\n")
        
        for name, method in self.METHODS.items():
            print(f"\n--- Method: {name} ---")
            T_ee_cam = self.solve(method)
            # verbose=True：输出各特征点细粒度误差
            error = self.evaluate_consistency(T_ee_cam, verbose=True)
            results[name] = {'T_ee_cam': T_ee_cam, 'error': error}
            print(f">>> {name} overall error: {error:.4f} mm\n")
        
        print(f"\n{'='*70}")
        print(f"Method Comparison Summary:")
        print(f"{'='*70}")
        for name, result in sorted(results.items(), key=lambda x: x[1]['error']):
            print(f"{name:12s}: {result['error']:6.3f} mm")
        print(f"{'='*70}\n")
        
        best_method = min(results.keys(), key=lambda k: results[k]['error'])
        best_result = results[best_method]
        
        # 样本充足时，先剔除离群帧，再重新比较所有方法
        if len(self.samples) >= 25:
            print(f"Best method (initial): {best_method} with {best_result['error']:.4f} mm error")
            filtered_samples, _ = self.evaluate_consistency(best_result['T_ee_cam'], verbose=False, remove_outliers=True)
            self.samples = filtered_samples
            
            results_filtered = {}
            print(f"\n{'='*70}")
            print("Evaluating all calibration methods (filtered dataset):")
            print(f"{'='*70}\n")
            for name, method in self.METHODS.items():
                print(f"\n--- Method: {name} (after removal) ---")
                T_ee_cam = self.solve(method)
                error = self.evaluate_consistency(T_ee_cam, verbose=True)
                results_filtered[name] = {'T_ee_cam': T_ee_cam, 'error': error}
                print(f">>> {name} overall error: {error:.4f} mm\n")
            
            print(f"\n{'='*70}")
            print("Method Comparison Summary (filtered):")
            print(f"{'='*70}")
            for name, result in sorted(results_filtered.items(), key=lambda x: x[1]['error']):
                print(f"{name:12s}: {result['error']:6.3f} mm")
            print(f"{'='*70}\n")
            
            best_method_filtered = min(results_filtered.keys(), key=lambda k: results_filtered[k]['error'])
            best_result_filtered = results_filtered[best_method_filtered]
            print(f"Updated best method: {best_method_filtered} with {best_result_filtered['error']:.4f} mm error\n")
            return best_result_filtered['T_ee_cam'], best_method_filtered, best_result_filtered['error']
        else:
            print(f"Best method: {best_method} with {best_result['error']:.4f} mm error\n")
            return best_result['T_ee_cam'], best_method, best_result['error']
    
    def save_result(self, T_ee_cam: np.ndarray, method: str, error: float,
                   output_file: str = 'data/results/eye_in_hand_calibration.yaml'):
        """将标定结果写入 YAML 文件。

        Args:
            T_ee_cam: 4x4 标定结果（cam->gripper）
            method: 使用的算法名
            error: 一致性误差（mm）
            output_file: 输出路径
        """
        position, quaternion = self.decompose_transform(T_ee_cam)
        euler_xyz = Rotation.from_matrix(T_ee_cam[:3, :3]).as_euler('xyz', degrees=True)
        
        output_path = Path(output_file)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        
        with open(output_path, 'w') as f:
            yaml.dump({
                'calibration_type': 'eye_in_hand',
                'calibration_result': {
                    'transformation': {
                        'translation': position,
                        'rotation': {
                            'quaternion': quaternion,
                            'euler_xyz_deg': euler_xyz.tolist()
                        },
                        'matrix': T_ee_cam.tolist()
                    },
                    'quality': {
                        'position_consistency_error_mm': float(error),
                        'num_samples': len(self.samples),
                        'algorithm': method
                    },
                    'source_frame': 'ee_link',
                    'target_frame': 'camera_color_optical_frame'
                }
            }, f, default_flow_style=False)
        
        print(f"\nSaved to: {output_path}")
        print(f"Method: {method}, Samples: {len(self.samples)}, Error: {error:.4f} mm")
        print(f"Translation: {position}")
        print(f"Rotation (deg): [{euler_xyz[0]:.2f}, {euler_xyz[1]:.2f}, {euler_xyz[2]:.2f}]")
    
    def run(self, output_file: str = 'data/results/eye_in_hand_calibration.yaml'):
        """执行完整流程：加载样本 → 求解最优方法 → 保存结果。"""
        self.load_samples()
        T_ee_cam, method, error = self.calibrate_all_methods()
        self.save_result(T_ee_cam, method, error, output_file)

def load_camera_intrinsics(intrinsics_file: str):
    with open(intrinsics_file, 'r') as f:
        data = yaml.safe_load(f)
    camera_matrix = np.array(data['camera_matrix']['data']).reshape(3, 3)
    dist_coeffs = np.array(data['distortion_coefficients']['data'])
    return camera_matrix, dist_coeffs


def main():
    """命令行入口。"""
    import sys
    
    samples_file = 'data/samples/calibration_samples.json'
    if len(sys.argv) > 1:
        samples_file = sys.argv[1]
    
    calibrator = EyeInHandCalibrator(samples_file)
    calibrator.run()

if __name__ == '__main__':
    main()
