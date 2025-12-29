#include <iostream>
#include <string>
#include <vector>

// OpenCV Headers
#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui.hpp>

// PCL Headers
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/statistical_outlier_removal.h> // 核心滤波头文件
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/filters/passthrough.h>
#include <pcl/surface/mls.h>

// 定义相机内参，分辨率为1280 * 720
const double FX = 900.0;
const double FY = 900.0;
const double CX = 640.0;
const double CY = 360.0;
const double DEPTH_SCALE = 1000.0;

using PointT = pcl::PointXYZRGB;

cv::Mat convertToRealsenseStyle(const cv::Mat & depth_16u);

void savePointCloud(const std::string & filename, const pcl::PointCloud<PointT>::Ptr & cloud) {
    if (pcl::io::savePCDFile(filename, *cloud) == -1) {
        std::cerr << "Error: Failed to save point cloud to " << filename << std::endl;
    } else {
        std::cout << "Point cloud saved to " << filename << std::endl;
    }
}

int main(int argc, char ** argv) {
    int IMG_NUM = 0;
    if(argc > 1){
        IMG_NUM = std::stoi(argv[1]);
    }
    // 检查数据类型
    std::cout << "数据类型: " << std::endl;
    std::cout << "CV_16U: " << CV_16U << std::endl;
    std::cout << "CV_8U: " << CV_8U << std::endl;

    std::string color_path = "./data_new/Color" + std::to_string(IMG_NUM) + ".png";
    std::string depth_path = "./data_new/depth_" + std::to_string(IMG_NUM) + ".png";
    cv::Mat depth_raw = cv::imread(depth_path, cv::IMREAD_UNCHANGED); // 读取原始16位数据
    cv::Mat color_img = cv::imread(color_path, cv::IMREAD_COLOR); // 读取原始图像
    if (color_img.empty()) {
        std::cerr << "Error: Cannot read image!" << color_path << std::endl;
        return -1;
    } else {
        std::cout << "color_img size: " << color_img.cols << "x" << color_img.rows << std::endl;
        std::cout << "color_img type: " << color_img.type() << std::endl;
        std::cout << "color_img channels: " << color_img.channels() << std::endl;
    }

    if (depth_raw.empty()) {
        std::cerr << "Error: Cannot read image!" << depth_path << std::endl;
        return -1;
    } else {
        std::cout << "depth_raw size: " << depth_raw.cols << "x" << depth_raw.rows << std::endl;
        std::cout << "depth_raw type: " << depth_raw.type() << std::endl;
        std::cout << "depth_raw channels: " << depth_raw.channels() << std::endl;
    }

    // --- 【新增】数据类型检查与自动修复 ---
    cv::Mat depth_img;

    if (depth_raw.channels() > 1 || depth_raw.depth() != CV_16U) {
        std::cout << "Warning: Input image is not a 16-bit single-channel depth image. Trying to convert..." << std::endl;
        
        cv::Mat temp;
        // 1. 如果是多通道 (如 RGBA/BGR)，先转为单通道灰度
        if (depth_raw.channels() == 3) {
            cv::cvtColor(depth_raw, temp, cv::COLOR_BGR2GRAY);
        } else if (depth_raw.channels() == 4) {
            cv::cvtColor(depth_raw, temp, cv::COLOR_BGRA2GRAY);
        } else {
            depth_raw.copyTo(temp);
        }

        if (temp.depth() == CV_8U) {
            temp.convertTo(depth_img, CV_16U, 256.0 / 1.0); // 将 0-255 映射到 0-65535 范围
        } else {
            temp.convertTo(depth_img, CV_16U);
        }
    } else {
        depth_img = depth_raw; 
    }

    assert(depth_img.size() == color_img.size());
    std::cout << "Original Image Size: " << depth_img.cols << "x" << depth_img.rows << std::endl;

    // 为了可视化和交互，将16位深度图转为8位伪彩图
    cv::Mat depth_vis = convertToRealsenseStyle(depth_img);

    // ---------------------------------------------------------
    // 2. 交互提取 ROI (对应右上图)
    // ---------------------------------------------------------
    std::cout << "Press SPACE or ENTER to confirm the ROI selection." << std::endl;
    cv::Rect roi = cv::selectROI("Select ROI", color_img, false, false);
    cv::destroyWindow("Select ROI");

    if (roi.width == 0 || roi.height == 0) {
        std::cerr << "Invalid ROI selection! Please select a valid region." << std::endl;
        return -1;
    }

    // 在可视化图上画框 (仅用于展示右上图效果)
    cv::rectangle(depth_vis, roi, cv::Scalar(0, 255, 0), 2);
    cv::imshow("ROI Selection", depth_vis);
    cv::waitKey(100); // 简单的刷新显示

    // ---------------------------------------------------------
    // 3. 根据 ROI 生成原始点云 (对应左下图)
    // ---------------------------------------------------------
    pcl::PointCloud<PointT>::Ptr cloud_roi(new pcl::PointCloud<PointT>);

    //深度图转为点云
    for (int v = roi.y; v < roi.y + roi.height; ++v) {
        for (int u = roi.x; u < roi.x + roi.width; ++u) {
            // 获取深度值 (uint16_t)
            unsigned short d = depth_raw.at<unsigned short>(v, u);
            if (d == 0) continue;  //无效深度

            // 像素坐标转相机坐标系
            // Z = depth / scale
            // X = (u - cx) * Z / fx
            // Y = (v - cy) * Z / fy
            float z = static_cast<float>(d) / DEPTH_SCALE;
            float x = (static_cast<float>(u) - CX) * z / FX;
            float y = (static_cast<float>(v) - CY) * z / FY;

            PointT p;
            p.x = x;
            p.y = y;
            p.z = z;
            p.r = color_img.at<cv::Vec3b>(v, u)[2];
            p.g = color_img.at<cv::Vec3b>(v, u)[1];
            p.b = color_img.at<cv::Vec3b>(v, u)[0];
            
            cloud_roi->points.push_back(p);
        }
    }

    // 创建滤波器对象
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(cloud_roi);            // 输入点云
    pass.setFilterFieldName("z");         // 设置过滤维度为 Z 轴
    pass.setFilterLimits(0.0, 1.0);       // 设置范围：0米 到 1米
    pass.filter(*cloud_roi);
    
    cloud_roi->width = cloud_roi->points.size();
    cloud_roi->height = 1;
    cloud_roi->is_dense = false;

    std::cout << "points after trunc: " << cloud_roi->points.size() << std::endl;

    // ---------------------------------------------------------
    // 4. 点云滤波 (对应右下图) - 核心思路
    // ---------------------------------------------------------
    pcl::PointCloud<PointT>::Ptr cloud_filtered(new pcl::PointCloud<PointT>);

    // 使用统计离群值移除 (Statistical Outlier Removal)
    // 1. 创建滤波器对象
    pcl::StatisticalOutlierRemoval<PointT> sor;
    
    // 2. 设置输入点云
    sor.setInputCloud(cloud_roi);
    
    // 3. 设置邻居点数 (MeanK)
    // 含义：计算每个点最近的 50 个点
    sor.setMeanK(5);
    
    // 4. 设置标准差倍数 (StddevMulThresh)
    // 含义：如果某点的平均距离大于 (全局平均距离 + 1.0 * 标准差)，则判定为噪声
    // 该值越小，过滤越严格（可能会把焊缝边缘也滤掉）；该值越大，保留的点越多
    sor.setStddevMulThresh(10.0);
    
    // 5. 执行滤波
    sor.filter(*cloud_filtered);

    std::cout << "points after filter: " << cloud_filtered->points.size() << std::endl;
    std::cout << "filter ratio: 1 / " << (float)cloud_roi->points.size() / (float)cloud_filtered->points.size() << std::endl;

    // ---------------------------------------------------------
    // 5. 可视化对比 (左下 vs 右下)
    // ---------------------------------------------------------
    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("Point Cloud Comparison"));
    viewer->initCameraParameters();
    viewer->getRenderWindow()->GlobalWarningDisplayOff();

    // 创建视口 (Viewport) 实现左右分屏
    int v1(0);
    viewer->createViewPort(0.0, 0.0, 0.5, 1.0, v1); // 左侧视口
    viewer->setBackgroundColor(0, 0, 0, v1);
    viewer->addText("Raw ROI Cloud", 10, 10, "v1_text", v1);
    
    //添加原始 ROI 点云
    pcl::visualization::PointCloudColorHandlerRGBField<PointT> rgb(cloud_roi);
    viewer->addPointCloud<PointT>(cloud_roi, rgb, "cloud_roi", v1);

    int v2(0);
    viewer->createViewPort(0.5, 0.0, 1.0, 1.0, v2); // 右侧视口
    viewer->setBackgroundColor(0.05, 0.05, 0.05, v2);
    viewer->addText("Filtered Cloud (SOR)", 10, 10, "v2_text", v2);

    // 添加滤波后点云 (绿色)
    pcl::visualization::PointCloudColorHandlerRGBField<PointT> rgb_filtered(cloud_filtered);
    viewer->addPointCloud<PointT>(cloud_filtered, rgb_filtered, "cloud_filtered", v2);

    savePointCloud("cloud_roi.pcd", cloud_roi);
    savePointCloud("cloud_filtered.pcd", cloud_filtered);

    // 设置点的大小
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud_roi");
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud_filtered");

    // 添加坐标轴
    // viewer->addCoordinateSystem(0.1);

    // 调整视角
    viewer->resetCamera();

    // 循环显示
    while (!viewer->wasStopped()) {
        viewer->spinOnce(100);
        // 保持 OpenCV 窗口响应
        cv::waitKey(10);
    }

    return 0;
}


cv::Mat convertToRealsenseStyle(const cv::Mat & depth_16u){
    cv::Mat depth_8u, depth_color;
    
    // 归一化
    // 为了让颜色分布更好，通常我们不使用全量程 (0-65535)，
    // 而是根据实际场景截断。比如只看 0-3米的范围 (3000mm)。
    // alpha = 255.0 / 3000.0 (假设想看3米以内的细节)
    // 或者使用 normalize 自动拉伸到 0-255
    cv::normalize(depth_16u, depth_8u, 0, 255, cv::NORM_MINMAX);
    depth_8u.convertTo(depth_8u, CV_8U);

    if (depth_8u.channels() == 1) {
        cv::applyColorMap(depth_8u, depth_color, cv::COLORMAP_JET);
    } else {
        // 如果通道数不是1，创建一个单通道版本
        cv::Mat depth_single_channel;
        cv::cvtColor(depth_8u, depth_single_channel, cv::COLOR_BGR2GRAY);
        cv::applyColorMap(depth_single_channel, depth_color, cv::COLORMAP_TURBO);
    }

    // 将无效深度(0)设为黑色
    // 创建一个掩膜：找出原始深度图中值为 0 的位置
    cv::Mat mask;

    // 确保输入是单通道再做比较，防止生成多通道掩膜
    if (depth_16u.channels() > 1) {
        cv::Mat temp;
        cv::cvtColor(depth_16u, temp, cv::COLOR_BGR2GRAY);
        cv::compare(temp, 0, mask, cv::CMP_EQ);
    } else {
        cv::compare(depth_16u, 0, mask, cv::CMP_EQ);
    }
    
    // 置黑无效区域
    depth_color.setTo(cv::Scalar(0, 0, 0), mask);

    return depth_color;
}