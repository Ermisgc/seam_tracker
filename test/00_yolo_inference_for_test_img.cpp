/**
 * @file 00_yolo_inference_for_test_img.cpp
 * @brief 测试 YOLO 模型在单张图片上的推理
 * @details 该程序主要用来测试YoloDetector类的实现是否正确，
 * 测试的过程依次为：加载预训练的 YOLO 模型，对单张图片进行推理，并在图片上绘制检测框。
 * 该测试用例也可以用来对任何的单张图片进行检测。
 * @example 
 *  ./bin/Release/00_yolo_inference_for_test_img --engine=yolov8_fp32.engine --image=test_color.png --thresh=0.50
 * @author ermis
 * @date 2025/12/23
 */


#include <iostream>
#include "yolo_detector.h"
#include "argument_parser.h"

int main(int argc, char* argv[]) {
    // 解析命令行参数
    ArgumentParser parser(argc, argv);
    std::string enginePath = parser.getString("engine", "yolov8_fp32.engine");
    std::string imagePath = parser.getString("image", "test_color.png");
    double confThreshold = parser.getDouble("thresh", 0.50);

    try {
        // 1. 实例化检测器
        // 确保 engine 已经用 trtexec 转换好
        std::cout << "[INFO] Loading engine from: " << enginePath << std::endl;
        YoloDetector detector(enginePath);

        // 2. 读取图片
        std::cout << "[INFO] Loading image from: " << imagePath << std::endl;
        cv::Mat img = cv::imread(imagePath);
        if (img.empty()) {
            std::cerr << "[ERROR] Image not found." << std::endl;
            return -1;
        }

        // 3. 执行检测
        std::cout << "[INFO] Running inference with confidence threshold: " << confThreshold << std::endl;
        DetectionResult res = detector.detect(img, confThreshold);

        // 4. 处理结果
        if (res.isValid) {
            std::cout << "Top Detection:" << std::endl;
            std::cout << "  Class ID: " << res.class_id << std::endl;
            std::cout << "  Confidence: " << res.confidence << std::endl;
            std::cout << "  Box: " << res.box << std::endl;

            // 画框
            cv::rectangle(img, res.box, cv::Scalar(0, 0, 255), 3);
            cv::putText(img, std::to_string(res.confidence), 
                        cv::Point(res.box.x, res.box.y - 10),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2);
            
            cv::imshow("Output", img);
            cv::waitKey(0);
            cv::destroyAllWindows();
        } else {
            std::cout << "No object detected above threshold." << std::endl;
        }

    } catch (const std::exception& e) {
        std::cerr << "Exception: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
