/**
 * @brief 主应用函数
 * @example 
 *  ./bin/Release/SeamTracker --cloud=test_pc.pcd --save=weld_cloud.pcd --show
 * @author ermis
 * @date 2025/12/28
 */
#include "realsense_driver.h"  //realsense数据获取
#include "yolo_detector.h"     //yolo目标检测
#include "pc_generator.h"      //生成点云
#include "weld_extractor.h"    //焊缝提取
#include "argument_parser.h"    //命令行参数解析
#include <pcl/visualization/pcl_visualizer.h>

int main(int argc, char** argv){
    // 解析命令行参数
    ArgumentParser parser(argc, argv);
    std::string enginePath = parser.getString("engine", "yolov8_fp32.engine");
    double confThreshold = parser.getDouble("thresh", 0.50);

    // 0. 加载各个资源
    RealsenseDriver rs;
    YoloDetector detector(enginePath);
    CameraIntrinsics intr = rs.getIntrinsics();
    std::cout << "[INFO] Camera Intrinsics: " << "fx: " << intr.fx << ", fy: " << intr.fy
              << ", cx: " << intr.cx << ", cy: " << intr.cy << ", scale: " << intr.scale << std::endl;

    PointCloudGenerator pcg(intr);  // 点云生成器
    WeldExtractor::Params params;
    WeldExtractor extractor(params);
    extractor.setDebug(false);

    pcl::visualization::PCLVisualizer::Ptr viewer;
    viewer = pcl::visualization::PCLVisualizer::Ptr(new pcl::visualization::PCLVisualizer("Weld Cloud Viewer"));
    viewer->getRenderWindow()->GlobalWarningDisplayOff();
    viewer->setBackgroundColor(0, 0, 0);
    viewer->addCoordinateSystem(0.01);
    viewer->initCameraParameters();

    // 预先添加两个空的点云占位，后续只 update
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr weld_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    
    // 初始化显示属性
    viewer->addPointCloud<pcl::PointXYZRGB>(cloud, "cloud");
    viewer->addPointCloud<pcl::PointXYZRGB>(weld_cloud, "weld_cloud");
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "cloud");
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "weld_cloud");
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 0.0, 1.0, 0.0, "weld_cloud"); // 绿色焊缝

    cv::Mat color_img, depth_img;
    std::cout << "[INFO] Loop started. Press 'q' in OpenCV window or 'x' in PCL window to exit." << std::endl;

    //数据统计
    size_t frame_count = 0, success_count = 0;

    //主循环
    while(!viewer->wasStopped()){
        if(!rs.capture(color_img, depth_img)){
            std::cerr << "[Error] Failed to capture images from RealSense." << std::endl;
            continue;
        }
        frame_count++;

        // 1. Yolo检测
        DetectionResult res = detector.detect(color_img, confThreshold);
        cv::Mat debug_img = color_img.clone();

        bool found_weld = false;
        if(res.isValid){
            // 绘制 2D 框
            cv::rectangle(debug_img, res.box, cv::Scalar(0, 255, 0), 2);
            cv::putText(debug_img, "Weld Detected", cv::Point(res.box.x, res.box.y - 5), 
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);

            // 扩大一点 ROI，防止切到边缘
            cv::Rect expanded_box(res.box.x - res.box.width / 2, res.box.y - res.box.height / 2,
                                2 * res.box.width, 2 * res.box.height);

            // 生成 点云
            auto roi_cloud = pcg.generate(depth_img, color_img, expanded_box);

            if (roi_cloud && !roi_cloud->empty()) {
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr temp_weld(new pcl::PointCloud<pcl::PointXYZRGB>);
                bool ok = extractor.process(roi_cloud, temp_weld);
                if (ok) {
                    // 更新用于显示的点云
                    pcl::copyPointCloud(*roi_cloud, *cloud);
                    pcl::copyPointCloud(*temp_weld, *weld_cloud);
                    found_weld = true;
                }
            }
        }

        //2D显示
        cv::imshow("RealSense Color", debug_img);
        char key = (char)cv::waitKey(1);
        if(key == 'q' || key == 27) break;  //27对应esc键

        //3D显示
        if (found_weld) {
            viewer->updatePointCloud(cloud, "cloud");
            viewer->updatePointCloud(weld_cloud, "weld_cloud");
            
            //居中显示
            pcl::PointXYZRGB center = weld_cloud->at(weld_cloud->size()/2);
            viewer->setCameraPosition(center.x, center.y, center.z - 0.2, center.x, center.y, center.z, 0, -1, 0);
        } 
        viewer->spinOnce(10);  //刷新PCL
    }

    return 0;
}
