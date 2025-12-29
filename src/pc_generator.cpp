#include "pc_generator.h"
#include <pcl/filters/statistical_outlier_removal.h> // 核心滤波头文件

// 定义深度值的范围，超出该范围的点将被过滤
static const float MIN_DEPTH = 0.0f;
static const float MAX_DEPTH = 1.0f;

PointCloudGenerator::PointCloudGenerator() {
    //这里设置默认的内参
    intrinsics_.fx = 900.0;   // 焦距 x
    intrinsics_.fy = 900.0;   // 焦距 y
    intrinsics_.cx = 640.0;   // 光心 x (通常是宽的一半)
    intrinsics_.cy = 360.0;   // 光心 y (通常是高的一半)
    intrinsics_.scale = 1000.0; // 深度因子 (输入像素值 / scale = 米)
}

PointCloudGenerator::PointCloudGenerator(const CameraIntrinsics& cam) : intrinsics_(cam) {}

/**
 * @brief 设置重建器对应的相机内参
 * @param cam 相机内参
 */
void PointCloudGenerator::setIntrinsics(const CameraIntrinsics& cam){
    intrinsics_ = cam;
}

PointCloudGenerator::PointCloud::Ptr PointCloudGenerator::generate(const cv::Mat& depth_img, const cv::Mat & color_img, const cv::Rect & roi){
    PointCloud::Ptr cloud(new PointCloud);
    if(depth_img.empty()){
        std::cerr << "[Error] Depth image is empty!" << std::endl;
        return nullptr;
    }

    if(roi.empty()){
        std::cerr << "[Error] ROI is empty!" << std::endl;
        return nullptr;
    }

    bool has_color = true;
    if(color_img.empty()){
        std::cerr << "[Warning] Color image is empty, so points' color will all be white!" << std::endl;
        has_color = false;
    }

    //用图像的ROI与yolo框取交集，确保ROI在图像内
    cv::Rect image_rect = cv::Rect(0, 0, depth_img.cols, depth_img.rows);
    cv::Rect safe_roi = roi & image_rect;

    // 预分配内存以提高速度
    cloud->is_dense = false;
    // cloud->points.reserve(cloud->width * cloud->height);

    for(int v = safe_roi.y; v < safe_roi.y + safe_roi.height; ++v){
        for(int u = safe_roi.x; u < safe_roi.x + safe_roi.width; ++u){
            unsigned short d_raw = depth_img.at<unsigned short>(v, u);
            if(d_raw == 0) continue;

            float z = d_raw / intrinsics_.scale;
            if(z < MIN_DEPTH || z > MAX_DEPTH) continue;

            PointT p;
            p.x = (u - intrinsics_.cx) * z / intrinsics_.fx;
            p.y = (v - intrinsics_.cy) * z / intrinsics_.fy;
            p.z = z;

            if(has_color){
                auto & color = color_img.at<cv::Vec3b>(v, u);
                p.r = color[2];
                p.g = color[1];
                p.b = color[0];
            } else{
                p.r = p.g = p.b = 255;
            }

            cloud->points.push_back(p);
        }
    }
    // cloud->points.shrink_to_fit();
    cloud->width = cloud->points.size();
    cloud->points.reserve(cloud->width * cloud->height);
    cloud->height = 1;

    //点云后处理的滤波操作，使用统计离群值移除 (Statistical Outlier Removal)
    try{
        pcl::StatisticalOutlierRemoval<PointT> sor;
        PointCloud::Ptr filtered_cloud(new PointCloud);
        sor.setInputCloud(cloud);
        sor.setMeanK(10);
        sor.setStddevMulThresh(10.0);
        sor.filter(*filtered_cloud);
        cloud = filtered_cloud;
    } catch(const pcl::PCLException& e){
        std::cerr << "[Error] Statistical Outlier Removal failed: " << e.what() << std::endl;
        return nullptr;
    }
    return cloud;
}
