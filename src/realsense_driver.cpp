#include "realsense_driver.h"

RealsenseDriver::RealsenseDriver(): align_to_color_(RS2_STREAM_COLOR) { }

RealsenseDriver::~RealsenseDriver() = default;


bool RealsenseDriver::init(){
    try {
        rs2::log_to_console(RS2_LOG_SEVERITY_ERROR);
        rs2::config cfg;
        
        // 配置流
        cfg.enable_stream(RS2_STREAM_DEPTH, 1280, 720, RS2_FORMAT_Z16, 30);
        cfg.enable_stream(RS2_STREAM_COLOR, 1280, 720, RS2_FORMAT_BGR8, 30);

        profile_ = pipe_.start(cfg);
        
        // 获取深度比例 (通常是 0.001)
        auto sensor = profile_.get_device().first<rs2::depth_sensor>();
        depth_scale_ = sensor.get_depth_scale();
        
        std::cout << "[RealSense] Camera started. Depth Scale: " << depth_scale_ << std::endl;
        return true;
    } catch (const rs2::error & e) {
        std::cerr << "[RealSense] Error: " << e.what() << std::endl;
        return false;
    }
}

bool RealsenseDriver::capture(cv::Mat & color_mat, cv::Mat & depth_mat){
    rs2::frameset frames = pipe_.wait_for_frames();

    frames = align_to_color_.process(frames);  // 将深度图对齐到彩图
    auto depth_frame = frames.get_depth_frame();
    auto color_frame = frames.get_color_frame();

    if(!color_frame || !depth_frame) return false;

    //这里强制深拷贝，避免realsense内部的函数不小心将它析构
    color_mat = cv::Mat(cv::Size(color_frame.get_width(), color_frame.get_height()), CV_8UC3, (void*)color_frame.get_data(), cv::Mat::AUTO_STEP).clone();
    depth_mat = cv::Mat(cv::Size(depth_frame.get_width(), depth_frame.get_height()), CV_16U, (void*)depth_frame.get_data(), cv::Mat::AUTO_STEP).clone();

    return true;
}

CameraIntrinsics RealsenseDriver::getIntrinsics(){
    auto video_stream = profile_.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
    rs2_intrinsics intr = video_stream.get_intrinsics();

    CameraIntrinsics my_intr;
    my_intr.fx = intr.fx;
    my_intr.fy = intr.fy;
    my_intr.cx = intr.ppx;
    my_intr.cy = intr.ppy;
    my_intr.scale = 1.0/depth_scale_; // 深度值单位转换为米

    return my_intr;    
}

static inline cv::Mat convertToRealsenseStyle(const cv::Mat & depth_16u){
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
