#ifndef PC_GENERATOR_H
#define PC_GENERATOR_H
#include "utils.h"

// OpenCV
#include <opencv2/opencv.hpp>

// PCL
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/passthrough.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>

/**
 * @brief 点云生成器类
 * 该类用于将深度图和彩色图转换为点云。
 */
class PointCloudGenerator {    
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW 
    using PointT = pcl::PointXYZRGB;
    using PointCloud = pcl::PointCloud<PointT>;
public:
    PointCloudGenerator();
    PointCloudGenerator(const CameraIntrinsics& cam);
    ~PointCloudGenerator() = default;

    /**
     * @brief 设置重建器对应的相机内参
     * @param cam 相机内参
     */
    void setIntrinsics(const CameraIntrinsics& cam);

    /**
     * @brief 将深度图和彩色图转换为点云
     * 
     * @param depth_img 深度图 (必须是 CV_16U 类型，即 16位无符号整数)
     * @param color_img 彩色图 (CV_8UC3) - 如果为空，则生成白色的点云
     * @param intrinsics 相机内参
     * @return PointCloud::Ptr 生成的点云指针
     */
    inline PointCloud::Ptr generate(const cv::Mat& depth_img, const cv::Mat& color_img){
        cv::Rect valid_box(0, 0, depth_img.cols, depth_img.rows);
        return generate(depth_img, color_img, valid_box);
    }

    /**
     * @brief 将深度图和彩色图转换为点云
     * 
     * @param depth_img 深度图 (必须是 CV_16U 类型，即 16位无符号整数)
     * @param color_img 彩色图 (CV_8UC3) - 如果为空，则生成纯白色的点云
     * @param box 点云截取框，一般由yolo识别获得 (如果为空，则生成整个点云)
     * @return PointCloud::Ptr 生成的点云指针
     */
    PointCloud::Ptr generate(const cv::Mat& depth_img, const cv::Mat & color_img, const cv::Rect & box);

private:
    CameraIntrinsics intrinsics_;
};
#endif // PC_GENERATOR_H
