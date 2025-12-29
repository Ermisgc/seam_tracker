/**
 * @file 02_extract_seam_weld_from_pc.cpp
 * @brief 从给定的点云中提取焊缝点云
 * @details 该程序用来测试WeldExtractor类的实现是否正确，以及用来查看提取的焊缝点云。
 * @example 
 *  ./bin/Release/02_extract_seam_weld_from_pc --cloud=test_pc.pcd --save=weld_cloud.pcd --show
 * @author ermis
 * @date 2025/12/27
 */

#include "weld_extractor.h"
#include "argument_parser.h"
#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <thread>

int main(int argc, char** argv) {
    using PointT = pcl::PointXYZRGB;
    using CloudT = pcl::PointCloud<PointT>;
    // 解析命令行参数
    ArgumentParser parser(argc, argv);
    std::string cloud_path = parser.getString("cloud", "test_pc.pcd");

    CloudT::Ptr cloud(new CloudT);
    if (pcl::io::loadPCDFile<PointT>(cloud_path, *cloud) < 0) {
        std::cerr << "[Error] Failed to load file: " << cloud_path << std::endl;
        return -1;
    }

    WeldExtractor::Params params;
    CameraIntrinsics intr;
    intr.fx = 900.0; intr.fy = 900.0;
    intr.cx = 640; intr.cy = 360;
    intr.scale = 1000.0;

    WeldExtractor extractor(params, &intr);
    extractor.setDebug(true);

    CloudT::Ptr weld_cloud(new CloudT);
    BoundingBox2D roi;

    bool ok = extractor.process(cloud, weld_cloud, &roi);
    if (!ok) {
        std::cerr << "[Error] Weld detection failed" << std::endl;
        return -1;
    }

    std::cout << "Weld points: " << weld_cloud->size() << std::endl;
    std::cout << "ROI: (" << roi.u_min << "," << roi.v_min
              << ") - (" << roi.u_max << "," << roi.v_max << ")\n";

    // 保存焊缝点云
    if (parser.hasFlag("save")) {
        std::string save_path = parser.getString("save", "weld_cloud.pcd");
        if (pcl::io::savePCDFileASCII(save_path, *weld_cloud) < 0) {
            std::cerr << "[Error] Failed to save file: " << save_path << std::endl;
            return -1;
        }
        std::cout << "[Info] Saved file: " << save_path << std::endl;
    }

    if (parser.hasFlag("show")) {
        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("Weld Cloud Viewer"));
        viewer->getRenderWindow()->GlobalWarningDisplayOff();
        pcl::visualization::PointCloudColorHandlerRGBField<pcl::PointXYZRGB> rgb(cloud);
        viewer->addPointCloud<pcl::PointXYZRGB>(cloud, rgb, "cloud");
        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "cloud");

        viewer->setBackgroundColor(0, 0, 0);
        viewer->addPointCloud(weld_cloud, "weld_cloud");
        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "weld_cloud");
        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 0.0, 1.0, 0.0, "weld_cloud");
        viewer->addCoordinateSystem(1.0);
        viewer->initCameraParameters();
        while (!viewer->wasStopped()) {
            viewer->spinOnce(100);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    return 0;
}
