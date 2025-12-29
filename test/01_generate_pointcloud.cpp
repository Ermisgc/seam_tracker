/**
 * @file 01_generate_pointcloud.cpp
 * @brief 根据深度图、颜色图和ROI生成点云
 * @details 该程序主要用来测试PointCloudGenerator类的实现是否正确，以及用来查看生成的点云。
 * @example 
 *  ./bin/Release/01_generate_pointcloud --depth=test_depth.png --image=test_color.png --roi=0,0,1280,720 --save=test_pc.pcd
 * @author ermis
 * @date 2025/12/25
 */

#include "pc_generator.h"
#include <pcl/visualization/pcl_visualizer.h>
#include "argument_parser.h"
#include <string>

int main(int argc, char** argv){
    // 解析命令行参数
    ArgumentParser parser(argc, argv);
    std::string depth_img_path = parser.getString("depth", "test_depth.png");
    std::string color_img_path = parser.getString("image", "test_color.png");
    std::string roi_str = parser.getString("roi", "0,0,1280,720");

    //解析roi字符串
    int x, y, w, h;
    sscanf(roi_str.c_str(), "%d,%d,%d,%d", &x, &y, &w, &h);
    cv::Rect roi(x, y, w, h);

    // 测试用相机内参
    CameraIntrinsics cam = {900.0, 900.0, 640.0, 360.0, 1000.0};

    // 初始化点云生成器
    PointCloudGenerator pc_gen(cam);

    cv::Mat depth_img = cv::imread(depth_img_path, cv::IMREAD_UNCHANGED);
    cv::Mat color_img = cv::imread(color_img_path, cv::IMREAD_COLOR);

    if (depth_img.empty()) {
        std::cerr << "[Error] Could not read depth image from " << depth_img_path << std::endl;
        return -1;
    }

    // 检查深度图是否为 16位 (CV_16U)
    if (depth_img.type() != CV_16U) {
        std::cerr << "[Warning] Depth image is not 16-bit unsigned. Values might be incorrect." << std::endl;
    }

    auto cloud = pc_gen.generate(depth_img, color_img, roi);
    
    if (!cloud) return -1;
    std::cout << "[INFO] Point cloud generated with " << cloud->size() << " points." << std::endl;

    // PCL 可视化
    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
    viewer->setBackgroundColor(0.1, 0.1, 0.1); // 深灰背景
    
    pcl::visualization::PointCloudColorHandlerRGBField<pcl::PointXYZRGB> rgb(cloud);
    viewer->addPointCloud<pcl::PointXYZRGB>(cloud, rgb, "sample cloud");
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "sample cloud");
    
    // 添加坐标轴 (红X, 绿Y, 蓝Z) - 长度 0.1m
    viewer->addCoordinateSystem(0.1); 
    viewer->initCameraParameters();
    viewer->getRenderWindow()->GlobalWarningDisplayOff();

    if(parser.has("save")){
        std::string save_path = parser.getString("save", "test_pc.pcd");
        savePointCloud(save_path, cloud);
    }

    std::cout << "[INFO] Displaying... Close window to exit." << std::endl;
    // 主循环 - 保持窗口打开直到用户关闭
    while (!viewer->wasStopped()) {
        viewer->spinOnce(100);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return 0;
}