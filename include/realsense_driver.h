#ifndef REALSENSE_DRIVER_H_
#define REALSENSE_DRIVER_H_
#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
#include "utils.h"

class RealsenseDriver{
public:
    RealsenseDriver();
    ~RealsenseDriver();

    /**
     * @brief 初始化Realsense相机 
     */
    bool init();

    /**
     * @brief 获取并转换帧
     */
    bool capture(cv::Mat & color_frame, cv::Mat & depth_frame);

    /**
     * @brief 获取相机内参
     */
    CameraIntrinsics getIntrinsics();

private:
    rs2::pipeline pipe_;
    rs2::pipeline_profile profile_;
    rs2::align align_to_color_;
    float depth_scale_;
};

#endif // REALSENSE_DRIVER_H_