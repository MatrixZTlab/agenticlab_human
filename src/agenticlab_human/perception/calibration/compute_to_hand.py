# coding=utf-8

"""
眼在手外 用采集到的图片信息和机械臂位姿信息计算 相机坐标系相对于机械臂基坐标系的 旋转矩阵和平移向量

"""

import os
import logging
import argparse
import sys
import json

import yaml
import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R

from libs.log_setting import CommonLog

np.set_printoptions(precision=8,suppress=True)

logger_ = logging.getLogger(__name__)
logger_ = CommonLog(logger_)


with open(os.path.join(os.path.dirname(__file__), "config.yaml"), 'r', encoding='utf-8') as file:
    data = yaml.safe_load(file)

XX = data.get("checkerboard_args").get("XX") #标定板的中长度对应的角点的个数
YY = data.get("checkerboard_args").get("YY") #标定板的中宽度对应的角点的个数
L = data.get("checkerboard_args").get("L")   #标定板一格的长度  单位为米

def prepare_calibration_data(images_path, csv_path, XX, YY, L):
    """
    加载图像和机器人位姿，根据角点检测的成功与否进行过滤，
    并返回用于标定的同步数据列表。
    """
    # 1. 加载所有机器人位姿
    if not os.path.exists(csv_path):
        logger_.error(f"位姿文件不存在: {csv_path}")
        sys.exit(1)
    tool_poses_raw = np.loadtxt(csv_path, delimiter=',', skiprows=1)
    num_total_poses = tool_poses_raw.shape[0]

    # 2. 获取所有图像文件
    image_files = sorted([f for f in os.listdir(images_path) if f.endswith('.jpg')])
    num_total_images = len(image_files)

    if not image_files:
        logger_.error(f"在目录 '{images_path}' 中没有找到.jpg格式的图片文件。")
        sys.exit(1)

    # 3. 检查初始数据是否匹配
    if num_total_images != num_total_poses:
        logger_.error(f"数据采集错误：图片数量 ({num_total_images}) 与位姿数量 ({num_total_poses}) 不匹配。请检查数据采集流程。")
        sys.exit(1)

    # 4. 迭代处理并过滤数据
    criteria = (cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 30, 0.001)
    objp = np.zeros((XX * YY, 3), np.float32)
    objp[:, :2] = np.mgrid[0:XX, 0:YY].T.reshape(-1, 2)
    objp = L * objp

    obj_points, img_points, successful_images = [], [], []
    R_tool, t_tool = [], []
    size = None

    for i, image_name in enumerate(image_files):
        image_file = os.path.join(images_path, image_name)
        img = cv2.imread(image_file)
        if img is None:
            logger_.warning(f"无法读取图片: {image_file}，已跳过。")
            continue
        
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        if size is None:
            size = gray.shape[::-1]
        elif size != gray.shape[::-1]:
            logger_.warning(f"图片 '{image_name}' 的尺寸与第一张图片不一致，已跳过。")
            continue

        ret, corners = cv2.findChessboardCorners(gray, (XX, YY), None)
        
        if ret:
            # 如果检测成功，则保留图像点和对应的机器人位姿
            logger_.info(f"成功检测到角点: {image_name}")
            successful_images.append(image_name)
            obj_points.append(objp)
            
            corners2 = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), criteria)
            if corners2 is not None and corners2.any():
                img_points.append(corners2)
            else:
                img_points.append(corners)

            # # 保留对应的机器人位姿
            # pose = tool_poses_raw[i]
            # translation = pose[0:3]
            # quaternion = pose[3:7]
            # rotation_matrix = R.from_quat(quaternion).as_matrix()
            # R_tool.append(rotation_matrix)
            # t_tool.append(translation)
            
            # 保留对应的机器人位姿
            pose = tool_poses_raw[i]
            
            # 原始位姿：末端(eef)在基座(base)坐标系中的位姿 T_base_to_eef
            translation_eef_in_base = pose[0:3]
            quaternion_eef_in_base = pose[3:7]
            R_base_to_eef = R.from_quat(quaternion_eef_in_base).as_matrix()

            # 求逆，得到基座(base)在末端(eef)坐标系中的位姿 T_eef_to_base
            # 旋转部分是原旋转矩阵的转置
            R_eef_to_base = R_base_to_eef.T
            # 平移部分是 -R.T * t
            t_eef_to_base = -np.dot(R_eef_to_base, translation_eef_in_base)

            R_tool.append(R_eef_to_base)
            t_tool.append(t_eef_to_base)
        else:
            # 如果检测失败，则忽略该图像和对应的位姿
            logger_.warning(f"未检测到角点: {image_name}。此图像及其对应位姿将被忽略。")

    if not obj_points:
        logger_.error("在所有图片中都没有成功找到标定板角点，无法进行标定。")
        sys.exit(1)
        
    logger_.info(f"总共 {num_total_images} 张图片，成功处理 {len(obj_points)} 张。")
    return obj_points, img_points, R_tool, t_tool, size, successful_images


def calibrate_camera_and_get_poses(obj_points, img_points, size):
    """标定相机并获取内参、畸变系数和位姿"""
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(obj_points, img_points, size, None, None)
    logger_.info(f"内参矩阵:\n:{mtx}")
    logger_.info(f"畸变系数:\n:{dist}")
    return ret, mtx, dist, rvecs, tvecs

def log_reprojection_error(obj_points, img_points, rvecs, tvecs, mtx, dist, successful_images):
    """计算并记录重投影误差"""
    all_per_view_errors = []
    for i in range(len(obj_points)):
        reprojected_points, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], mtx, dist)
        error = cv2.norm(img_points[i], reprojected_points, cv2.NORM_L2) / len(reprojected_points)
        all_per_view_errors.append(error)

    mean_error = np.mean(all_per_view_errors)
    max_error = np.max(all_per_view_errors)
    max_error_idx = np.argmax(all_per_view_errors)
    max_error_image = successful_images[max_error_idx]

    logger_.info(f"重投影误差 (Re-projection Error):")
    logger_.info(f"  - 平均值 (Mean): {mean_error} pixels")
    logger_.info(f"  - 最大值 (Max): {max_error} pixels (来自图片: {max_error_image})")
    print("-----------------------------------------------------")

def calculate_hand_eye_extrinsics(R_tool, t_tool, rvecs, tvecs):
    """执行手眼标定"""
    calib_rotation, calib_translation = cv2.calibrateHandEye(R_tool, t_tool, rvecs, tvecs, cv2.CALIB_HAND_EYE_TSAI)
    return calib_rotation, calib_translation


def log_hand_eye_error(R_tool, t_tool, rvecs, tvecs, calib_rotation, calib_translation):
    """
    评估并记录“眼在手外”(Eye-on-Hand)手眼标定的误差（V2：输入位姿为 T_eef_to_base）。

    该函数通过计算每次测量中“标定板相对于工具末端”的位姿来评估标定精度。
    在理想情况下，这个位姿 (T_tool_to_board) 应该是一个不变量。
    本函数的目的就是检查这个理论不变量在所有测量中的一致性。

    Args:
        R_tool (list): 【注意】机器人基座(base)相对于末端(eef)的旋转矩阵列表 (构成 T_eef_to_base)。
        t_tool (list): 【注意】机器人基座(base)相对于末端(eef)的平移向量列表 (构成 T_eef_to_base)。
        rvecs (list): 标定板相对于相机的旋转向量列表 (Rodrigues 格式, 构成 T_cam_to_board)。
        tvecs (list): 标定板相对于相机的平移向量列表 (构成 T_cam_to_board)。
        calib_rotation (np.ndarray): 标定结果，相机相对于基座的旋转矩阵 (T_base_to_cam)。
        calib_translation (np.ndarray): 标定结果，相机相对于基座的平移向量 (T_base_to_cam)。
    """
    num_poses = len(R_tool)
    if num_poses < 2:
        logger_.warning("输入的位姿数量少于2，无法进行有意义的误差评估。")
        return

    # 1. 组装“眼在手外”的标定结果矩阵 T_base_to_cam (即 X)
    T_base_to_cam = np.eye(4)
    T_base_to_cam[:3, :3] = calib_rotation
    T_base_to_cam[:3, 3] = calib_translation.flatten()

    # 2. 遍历所有位姿，计算理论上的不变量 T_tool_to_board
    # 其推导公式为: T_tool_to_board = T_tool_to_base @ T_base_to_cam @ T_cam_to_board
    invariant_transforms = []
    for i in range(num_poses):
        # 【主要修改点】
        # 直接根据输入组装 T_tool_to_base 矩阵，因为输入已经是基座相对于末端的位姿。
        # 无需再进行矩阵求逆操作。
        T_tool_to_base = np.eye(4)
        T_tool_to_base[:3, :3] = R_tool[i]
        T_tool_to_base[:3, 3] = t_tool[i].flatten()

        # 组装 T_cam_to_board (即 B_i)
        T_cam_to_board = np.eye(4)
        R_cam_to_board, _ = cv2.Rodrigues(rvecs[i])
        T_cam_to_board[:3, :3] = R_cam_to_board
        T_cam_to_board[:3, 3] = tvecs[i].flatten()

        # 计算当前测量下的不变量 T_tool_to_board
        T_tool_to_board = T_tool_to_base @ T_base_to_cam @ T_cam_to_board
        invariant_transforms.append(T_tool_to_board)

    # 3. 评估不变量的一致性作为误差 (此部分逻辑与之前完全相同)
    translations = [T[:3, 3] for T in invariant_transforms]
    rotations_mat = [T[:3, :3] for T in invariant_transforms]

    avg_translation = np.mean(translations, axis=0)
    ref_rotation = rotations_mat[0] # 使用第一个姿态作为旋转参考

    translation_errors, rotation_errors = [], []
    for i in range(num_poses):
        t_error = np.linalg.norm(translations[i] - avg_translation)
        translation_errors.append(t_error * 1000)

        R_diff = np.dot(rotations_mat[i], ref_rotation.T)
        r_diff_vec, _ = cv2.Rodrigues(R_diff)
        angle_rad = np.linalg.norm(r_diff_vec)
        rotation_errors.append(np.rad2deg(angle_rad))

    # 4. 记录并打印误差统计信息
    logger_.info("--- “眼在手外”手眼标定外参精度评估 (输入: T_eef_to_base) ---")
    logger_.info(f"  - 平均平移误差: {np.mean(translation_errors):.4f} mm")
    logger_.info(f"  - 最大平移误差: {np.max(translation_errors):.4f} mm")
    logger_.info(f"  - 均方根平移误差 (RMSE): {np.sqrt(np.mean(np.square(translation_errors))):.4f} mm")
    logger_.info(f"  - 平均旋转误差: {np.mean(rotation_errors):.4f} 度")
    logger_.info(f"  - 最大旋转误差: {np.max(rotation_errors):.4f} 度")
    logger_.info(f"  - 均方根旋转误差 (RMSE): {np.sqrt(np.mean(np.square(rotation_errors))):.4f} 度")

def save_results(output_path, rotation_matrix, translation_vector, camera_matrix, dist_coeffs):
    """将标定结果保存到JSON文件"""
    rotation = R.from_matrix(rotation_matrix)
    quaternion = rotation.as_quat()

    results = {
        "hand_eye_extrinsics": {
            "rotation_matrix": rotation_matrix.tolist(),
            "translation_vector": translation_vector.tolist(),
            "quaternion_xyzw": quaternion.tolist()
        },
        "camera_intrinsics": {
            "camera_matrix": camera_matrix.tolist(),
            "distortion_coefficients": dist_coeffs.tolist()
        }
    }

    try:
        with open(output_path, 'w') as f:
            json.dump(results, f, indent=4)
        logger_.info(f"标定结果已成功保存到: {output_path}")
    except Exception as e:
        logger_.error(f"保存结果到JSON文件时出错: {e}")

def main():
    """主执行函数"""
    parser = argparse.ArgumentParser(description="Eye-to-Hand calibration script. Provide the path to the data folder.")
    parser.add_argument("images_path", help="Path to the folder containing calibration images and RobotToolPose.csv")
    args = parser.parse_args()

    # 1. 加载并过滤数据
    csv_file = os.path.join(args.images_path, "RobotToolPose.csv")
    obj_points, img_points, R_tool, t_tool, size, successful_images = prepare_calibration_data(
        args.images_path, csv_file, XX, YY, L
    )
    
    # 2. 标定相机
    ret, mtx, dist, rvecs, tvecs = calibrate_camera_and_get_poses(obj_points, img_points, size)
    
    # 3. 计算并记录重投影误差
    log_reprojection_error(obj_points, img_points, rvecs, tvecs, mtx, dist, successful_images)
    
    # 4. 执行手眼标定
    rotation_matrix, translation_vector = calculate_hand_eye_extrinsics(R_tool, t_tool, rvecs, tvecs)
    
    # 5. 评估手眼标定误差
    log_hand_eye_error(R_tool, t_tool, rvecs, tvecs, rotation_matrix, translation_vector)

    # 6. 打印并保存最终结果
    logger_.info(f"最终得到的手眼变换（相机->末端）旋转矩阵是:\n {rotation_matrix}")
    logger_.info(f"最终得到的手眼变换（相机->末端）平移向量是:\n {translation_vector}")
    
    output_filepath = os.path.join(args.images_path, 'calibration_results.json')
    save_results(output_filepath, rotation_matrix, translation_vector, mtx, dist)

if __name__ == '__main__':
    main()

