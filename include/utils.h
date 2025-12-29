#ifndef UTILS_H
#define UTILS_H
#include <string>
#include <iostream>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>

// 相机内参结构体
struct CameraIntrinsics {
    double fx; // x轴焦距
    double fy; // y轴焦距
    double cx; // x轴光心
    double cy; // y轴光心
    double scale; // 深度比例因子 (例如 1000.0 表示 pixel值 1000 = 1米)
};

inline void savePointCloud(const std::string & filename, const pcl::PointCloud<pcl::PointXYZRGB>::Ptr & cloud) {
    auto suffix = filename.substr(filename.find_last_of(".") + 1);
    if (suffix == "pcd") {
        if (pcl::io::savePCDFile(filename, *cloud) == -1) std::cerr << "[Error] Failed to save point cloud to " << filename << std::endl;
        else std::cout << "[INFO] Point cloud saved to " << filename << std::endl;
    } else if (suffix == "ply") {
        if (pcl::io::savePLYFile(filename, *cloud) == -1) std::cerr << "[Error] Failed to save point cloud to " << filename << std::endl;
        else std::cout << "[INFO] Point cloud saved to " << filename << std::endl;
    } else {
        std::cerr << "[Error] Unknown file suffix: " << suffix << std::endl;
    }
}

inline pcl::PointCloud<pcl::PointXYZRGB>::Ptr loadPointCloud(const std::string & filename) {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    auto suffix = filename.substr(filename.find_last_of(".") + 1);
    if (suffix == "pcd") {
        if (pcl::io::loadPCDFile(filename, *cloud) == -1) std::cerr << "[Error] Failed to load point cloud from " << filename << std::endl;
        else std::cout << "[INFO] Point cloud loaded from " << filename << std::endl;
    } else if (suffix == "ply") {
        if (pcl::io::loadPLYFile(filename, *cloud) == -1) std::cerr << "[Error] Failed to load point cloud from " << filename << std::endl;
        else std::cout << "[INFO] Point cloud loaded from " << filename << std::endl;
    } else {
        std::cerr << "[Error] Unknown file suffix: " << suffix << std::endl;
    }
}
#endif // UTILS_H