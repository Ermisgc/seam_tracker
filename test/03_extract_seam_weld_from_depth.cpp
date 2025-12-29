/**
 * @file extract_seam_weld_from_depth.cpp
 * @brief 从最原始的深度图、彩图中提取焊缝点云
 * @example
 * 检测单张图片：
 *  ./bin/Release/03_extract_seam_weld_from_depth --depth=test_depth.png --image=test_color.png --engine=yolov8_fp32.engine --thresh=0.50 --show
 * 检测一组文件夹：
 *  ./bin/Release/03_extract_seam_weld_from_depth -r --depth=data_new/depth/ --image=data_new/color/ --engine=yolov8_fp32.engine --thresh=0.50 --show
 * @author ermis
 * @date 2025/12/28
 */

#include "weld_extractor.h"
#include "pc_generator.h"
#include "yolo_detector.h"
#include "argument_parser.h"
#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <thread>
#include <filesystem>

int main(int argc, char** argv){
    // 解析命令行参数
    ArgumentParser parser(argc, argv);
    std::string enginePath = parser.getString("engine", "yolov8_fp32.engine");
    double confThreshold = parser.getDouble("thresh", 0.50);

    // 0. 加载各个资源
    YoloDetector detector(enginePath);
    CameraIntrinsics intr;
    intr.fx = 900.0; intr.fy = 900.0;
    intr.cx = 640; intr.cy = 360;
    intr.scale = 1000.0;
    PointCloudGenerator pcg(intr);  // 点云生成器

    WeldExtractor::Params params;
    WeldExtractor extractor(params);
    extractor.setDebug(false);

    pcl::visualization::PCLVisualizer::Ptr viewer;
    if(parser.hasFlag("show")){
        viewer = pcl::visualization::PCLVisualizer::Ptr(new pcl::visualization::PCLVisualizer("Weld Cloud Viewer"));
        viewer->getRenderWindow()->GlobalWarningDisplayOff();
        viewer->setBackgroundColor(0, 0, 0);
        viewer->addCoordinateSystem(0.01);
        viewer->initCameraParameters();
    }

    std::vector<std::string> depth_images;
    std::vector<std::string> color_images;
    if(parser.has("r")){
        // 遍历深度图文件夹下的所有png文件
        for (const auto& entry : std::filesystem::directory_iterator(parser.getString("depth"))) {
            if (entry.path().extension() == ".png") {
                depth_images.push_back(entry.path().string());
            }
        }
        // 遍历彩图文件夹下的所有png文件
        for (const auto& entry : std::filesystem::directory_iterator(parser.getString("image"))) {
            if (entry.path().extension() == ".png") {
                color_images.push_back(entry.path().string());
            }
        }
        //两者根据名字对应起来，例如，depth/00.png对应color/00.png
        std::sort(depth_images.begin(), depth_images.end());
        std::sort(color_images.begin(), color_images.end());
        for (size_t i = 0; i < depth_images.size(); ++i) {
            std::cout << "Depth: " << depth_images[i] << " | Color: " << color_images[i] << std::endl;
        }
    } else {
        std::string depth_img_path = parser.getString("depth", "test_depth.png");
        std::string color_img_path = parser.getString("image", "test_color.png");
        depth_images.push_back(depth_img_path);
        color_images.push_back(color_img_path);
    }
    
    assert(depth_images.size() == color_images.size());

    int n = depth_images.size();
    int success = 0;  // 成功处理的图像数量
    std::vector<std::string> failed_images;  // 失败处理的图像索引
    std::vector<std::string> failed_reasons;  // 失败处理的图像原因

    for(int i = 0; i < n; ++i){
        std::string depth_img_path = depth_images[i];
        std::string color_img_path = color_images[i];

        std::cout << "***************************************************" << std::endl;
        std::cout << "[INFO] Processing image: " << depth_img_path << " ...  " << std::endl;
        cv::Mat color_img = cv::imread(color_img_path);
        cv::Mat depth_img = cv::imread(depth_img_path, cv::IMREAD_UNCHANGED);
        if (depth_img.empty()) {
            std::cerr << "[ERROR] Depth image not found." << std::endl;
            failed_images.push_back(depth_img_path);
            failed_reasons.push_back("Depth image not found.");
            continue;
        }

        // 检查深度图是否为 16位 (CV_16U)
        if (depth_img.type() != CV_16U) {
            std::cerr << "[Warning] Depth image is not 16-bit unsigned. Values might be incorrect." << std::endl;
        }

        if (color_img.empty()) {
            std::cerr << "[ERROR] Color image not found." << std::endl;
            failed_images.push_back(depth_img_path);
            failed_reasons.push_back("Color image not found.");
            continue;
        }

        // 1. Yolo检测
        std::cout << "----------------------------------------" << std::endl;
        std::cout << "[INFO] Yolov8 Detecting ...  " << std::endl;

        DetectionResult res = detector.detect(color_img, confThreshold);

        // 打印Yolo检测结果
        if (res.isValid) {
            std::cout << "[INFO] Yolo Confidence: " << res.confidence << std::endl;
        } else {
            std::cout << "[ERROR] No object detected above threshold." << std::endl;
            failed_images.push_back(depth_img_path);
            failed_reasons.push_back("No object detected above threshold.");
            continue;
        }

        // 2. 生成点云
        std::cout << "----------------------------------------" << std::endl;
        std::cout << "[INFO] Generating point cloud ...  " << std::endl;
        // 将res.box往四周分别扩大一倍:
        cv::Rect expanded_box(res.box.x - res.box.width / 2, res.box.y - res.box.height / 2,
                            2 * res.box.width, 2 * res.box.height);
        
        auto cloud = pcg.generate(depth_img, color_img, expanded_box);

        if (!cloud) {
            std::cerr << "[ERROR] Failed to generate point cloud." << std::endl;
            failed_images.push_back(depth_img_path);
            failed_reasons.push_back("Failed to generate point cloud.");
            continue;
        } else {
            std::cout << "[INFO] Point cloud generated with " << cloud->size() << " points." << std::endl;
        }

        // 3. 提取焊缝点云
        std::cout << "----------------------------------------" << std::endl;
        std::cout << "[INFO] Extracting weld point cloud ...  " << std::endl;

        
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr weld_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
        bool ok = extractor.process(cloud, weld_cloud);

        if (!ok) {
            std::cerr << "[ERROR] Failed to extract weld point cloud." << std::endl;
            failed_images.push_back(depth_img_path);
            failed_reasons.push_back("Failed to extract weld point cloud.");
            continue;
        } else {
            std::cout << "[INFO] Weld points: " << weld_cloud->size() << std::endl;
        } 

        if (parser.hasFlag("show")) {
            viewer->removeAllPointClouds();
            pcl::visualization::PointCloudColorHandlerRGBField<pcl::PointXYZRGB> rgb(cloud);
            viewer->addPointCloud<pcl::PointXYZRGB>(cloud, rgb, "cloud");
            viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "cloud");

            viewer->addPointCloud(weld_cloud, "weld_cloud");
            viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "weld_cloud");
            viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 0.0, 1.0, 0.0, "weld_cloud");

            viewer->spinOnce();
        }

        std::cout << "[INFO] Weld point cloud generated with " << weld_cloud->size() << " points." << std::endl;
        success++;
    }

    //打印成功处理的图像数量
    std::cout << "[INFO] Successfully processed " << success << " out of " << n << " images." << std::endl;

    // 打印失败处理的图像路径和原因
    for (int i = 0; i < failed_images.size(); ++i) {
        std::cout << "[ERROR] " << failed_images[i] << " - " << failed_reasons[i] << std::endl;
    }
}