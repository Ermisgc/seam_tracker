# Seam Tracker

Seam Tracker 是一个基于点云和深度图像的焊缝检测与跟踪系统，结合了深度学习、点云处理和计算机视觉技术，用于自动化焊接场景中的焊缝识别与定位。

## 项目概述

本项目旨在开发一个高精度的焊缝检测系统，通过以下技术路径实现：
1. 使用 YOLOv8 深度学习模型进行焊缝的初步检测
2. 将深度图像转换为点云数据
3. 在点云中精确定位焊缝位置
4. 根据提取出来的焊缝位置，生成后续焊缝跟踪的路径

## 技术栈

- **编程语言**: C++17
- **点云处理**: PCL (Point Cloud Library)
- **计算机视觉**: OpenCV
- **深度学习推理**: NVIDIA TensorRT
- **CUDA**: GPU 加速计算
- **构建系统**: CMake

## 前序项目
本项目要直接使用训练好的yolov8网络模型，模型的训练过程参考项目[yolo_for_seam_tracker](https://github.com/Ermisgc/yolo_for_seam_tracker)

## 依赖项

- PCL (Point Cloud Library)
- OpenCV 4.x
- CUDA Toolkit 12.4
- NVIDIA TensorRT
- CMake 3.10+
- realSense2 相机 SDK (编译时参数增加`-DBUILD_WITH_STATIC_CRT=OFF`)

## 项目结构
```
seam_tracker/
├── include/
├── src/
├── test/
├── .gitignore
├── autobuild.sh
├── yolov8_fp32.engine
├── param.conf
├── test_color.png
├── test_depth.png
├── CMakeLists.txt
├── README.md
```
## 功能模块

### 1. YOLO 检测器 (YoloDetector)
- 使用 TensorRT 加速的 YOLOv8 模型
- 实现高效的图像中焊缝检测
- 支持 FP32/FP16 模型推理

### 2. 点云生成器 (PointCloudGenerator)
- 将深度图像转换为 3D 点云
- 应用相机内参进行坐标变换
- 支持 RGB-D 数据融合

### 3. 焊缝提取器 (WeldExtractor)
- 对点云进行预处理（体素滤波、统计滤波）
- 使用 RANSAC 算法拟合圆柱模型
- 基于几何特征提取焊缝区域
- 将 3D 焊缝投影到 2D 图像生成 ROI

## 可执行程序

### 00_yolo_inference_for_test_img
- 用于测试 YOLO 模型的推理功能，可以加载任意图像文件进行检测
- 接收图像文件作为输入，输出检测结果

### 01_generate_pointcloud
- 将深度图转换为点云数据
- 生成彩色点云用于可视化

### 02_extract_seam_weld_from_pc
- 从给定的点云中提取焊缝点云，并根据参数配置进行筛选
- 测试 WeldExtractor 类的功能

### 03_extract_seam_weld_from_depth
- 从原始深度图和彩图中提取焊缝点云
- 集成了 YOLO 检测、点云生成和焊缝提取功能

## 构建说明

### Windows 环境

1. 确保已安装所有依赖项
2. 运行自动构建脚本：

```bash
./autobuild.sh
```

或者手动构建：

```bash
mkdir -p build
cd build
cmake -DCMAKE_CXX_FLAGS="-W0" -G "Visual Studio 17 2022" -A x64 ..
cmake --build . --config Release --verbose --parallel 4
```

构建完成后，可执行文件将位于 `bin/Release/` 目录。

## 使用方法

### 从点云提取焊缝
```bash
./bin/Release/02_extract_seam_weld_from_pc --cloud=test_pc.pcd --save=weld_cloud.pcd --show
```

### 从深度图和彩图提取焊缝
```bash
# 检测单张图片
./bin/Release/03_extract_seam_weld_from_depth --depth=test_depth.png --image=test_color.png --engine=yolov8_fp32.engine --thresh=0.50 --show

# 检测一组文件夹
./bin/Release/03_extract_seam_weld_from_depth -r --depth=data_new/depth/ --image=data_new/color/ --engine=yolov8_fp32.engine --thresh=0.50 --show
```

## 算法流程

1. **深度学习检测**: 使用 YOLO 模型在图像中定位焊缝区域
2. **点云生成**: 将深度图像转换为 3D 点云
3. **点云预处理**: 体素滤波、统计滤波去除噪声
4. **几何建模**: 使用 RANSAC 拟合圆柱模型
5. **焊缝提取**: 基于点到圆柱面距离提取焊缝区域
6. **聚类分析**: 对焊缝点进行聚类，提取主要焊缝
7. **ROI生成**: 将 3D 焊缝投影到 2D 图像生成感兴趣区域

## 参数配置

WeldExtractor 类包含多个可调参数：
- 体素下采样尺寸 (voxel_leaf_size)
- 统计滤波参数 (sor_mean_k, sor_stddev_mul)
- 圆柱拟合参数 (radius_min/max, dist_thresh)
- 焊缝高度阈值 (weld_height_min/max)
- 聚类参数 (cluster_tolerance, cluster_min/max_size)
