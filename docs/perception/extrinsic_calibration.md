## 标定版参数 
### 1. DFvision Q12-340-25, 12*9 确切的安装位置和姿态不重要，但“绝对固定”非常重要。
 需要修改项目中的 config.yaml 文件。 
 OpenCV 寻找角点（cv2.findChessboardCorners）和构建3D物理坐标点（objp）的过程需要用到新标定版的参数。
 XX(横向内角点数)=11, YY(纵向内角点数)=8  内部角点数（格子数减 1）L=0.025


## 标定流程 （眼在手外 compute_to_hand）
### 1. 采集相机数据
连接设备，固定： 将标定板固定在机械臂末端，同时将相机固定在外部某处保持不动。
运行采集脚本： 运行 collect_data.py 注意： 需要自己拿内参（intrinsic）
调整姿态并拍摄： 拖动机械臂末端， 按下键盘上的 s 键进行当前位姿和图像的数据采集，重复15次。（注意：标定板平面需要和相机镜头保持一定的倾斜角度，不能完全平行。）

### 2. 采集robot pose数据
compute_to_hand.py 用的是 quat， flexivrdk读出来的也是quat，不用tcp转换了。注意： tcp = self.robot.states().tcp_pose [x, y, z, qw, qx, qy, qz]
Reassemble pose to desired format， pose_data = [x, y, z, qx, qy, qz, qw], scipy default order
按s保存pose 到 文件， 结果保存在 RobotToolPose.csv， re-enter freedrive mode

### 3. 计算标定结果
在采集完 15-20 组有效的不同姿态数据（图片+位姿）后， 运行compute_to_hand.py
脚本会自动提取图像中的棋盘格角点，结合记录的机械臂基坐标系相对于机械臂末端的位姿，运用 Tsai 方法进行标定。
最终输出：得到相机坐标系相对于机械臂基坐标系的旋转矩阵（Rotation Matrix）和平移向量（Translation Vector）。T_eff_to_base

## 标定方法
Tsai方法
cv2.calibrateHandEye， cv2.CALIB_HAND_EYE_TSAI 求解 AX=XB 


