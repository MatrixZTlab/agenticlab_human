# Camera Usage

当前普通相机入口在 `src/agenticlab_human/perception/camera/`。主路径是
Orbbec SDK，相机返回 RGB 图和已经对齐到 RGB 坐标系的 depth。

## 1. One-shot RGB-D capture

推荐入口是 `cam_capture.py`，它包装了底层 Orbbec pipeline。

```bash
python -m agenticlab_human.perception.camera.cam_capture \
  --which-cam Orbbec \
  --save-dir output/orbbec_captures
```

保存内容：

```text
color_<timestamp>.png
depth_<timestamp>.png
```

其中 color 是 RGB 图，depth 是毫米单位的 16-bit PNG。想先看预览再保存：

```bash
python -m agenticlab_human.perception.camera.cam_capture \
  --which-cam Orbbec \
  --save-dir output/orbbec_captures \
  --preview
```

预览窗口中按 `q` 退出并保存最后一帧。

## 2. Python API

给 planner 或 perception pipeline 复用时，直接使用 `CameraCapture`：

```python
from agenticlab_human.perception.camera.cam_capture import CameraCapture

with CameraCapture("Orbbec") as camera:
    rgb, depth_mm = camera.capture()
    pil_image = camera.capture_pil()
    capture = camera.capture_with_metadata()
```

返回约定：

- `rgb`: `uint8[H, W, 3]`，RGB 顺序。
- `depth_mm`: `float32[H, W]`，单位是 millimeter。
- `capture.intrinsics`: 当前 RGB 对齐流的 `fx, fy, cx, cy, width, height`。
- `capture.sync_delta_ms`: RGB/depth 时间戳差值。

`orbbec_capture.py` 是更底层的实现。只有在需要 runtime intrinsics、timestamp
或 sync 检查细节时才直接使用它。

## 3. Color video recording

只录制彩色视频，不保存 depth：

```bash
python -m agenticlab_human.perception.camera.orbbec_video \
  --out output/orbbec_color.mp4 \
  --seconds 10
```

默认会打开 preview。按 `q` 或 `ESC` 可以提前停止。无窗口环境可加：

```bash
--no-preview
```

## 4. Pixel to camera XYZ

`cam_capture.py` 里提供了一个简单工具函数：

```python
from agenticlab_human.perception.camera.cam_capture import pixel_to_camera_3d

p_camera = pixel_to_camera_3d(
    point_2d=(u, v),
    depth_image=depth_mm,
    camera_intrinsics=intrinsic_matrix,
    factor_depth=1000.0,
)
```

输入 depth 是毫米时，输出 `p_camera` 是米。

## 5. Calibration helpers

标定相关脚本在 `src/agenticlab_human/perception/calibration/`。这些脚本主要用于
采集棋盘格图片、保存机器人 TCP pose，并计算手眼外参。

相机图片采集辅助脚本：

```bash
python src/agenticlab_human/perception/calibration/collect_data_orbbec.py
```

这是标定采图辅助入口；普通 RGB-D 采集优先使用上面的 `cam_capture.py`。

交互方式：

- `c`: 保存当前彩色图。
- `i`: 保存当前相机内参到 `intrinsics.json`。
- `ESC`: 退出。

保存目录默认在：

```text
src/agenticlab_human/perception/calibration/data/<timestamp>/
```

X5 TCP pose 采集：

```bash
python -m agenticlab_human.perception.calibration.save_pose_x5 \
  --server-url http://192.168.1.15:8000 \
  --arm left \
  --output path/to/RobotToolPose.csv \
  --skip-home
```

交互方式：

- 直接回车或 `s`: 保存当前 TCP pose。
- 输入 7 个关节角度，单位 degree: 移动到该姿态。
- `h`: 回 home。
- `p`: 打印当前状态。
- `q`: 退出。

CSV 格式：

```text
pos_x,pos_y,pos_z,quat_x,quat_y,quat_z,quat_w
```

计算外参时，图片目录里需要有 `.jpg` 标定图和同名流程采集得到的
`RobotToolPose.csv`：

```bash
# 眼在手外: camera fixed in world / robot moves board
python src/agenticlab_human/perception/calibration/compute_to_hand.py path/to/data_dir

# 眼在手上: camera mounted on end-effector
python src/agenticlab_human/perception/calibration/compute_in_hand.py path/to/data_dir
```

棋盘格参数来自：

```text
src/agenticlab_human/perception/calibration/config.yaml
```

计算结果写入：

```text
path/to/data_dir/calibration_results.json
```

确认结果后，再把对应 camera 的 intrinsics 和 `handeye_calibration` 写入
`configs/perception/camera_config.yaml`。
