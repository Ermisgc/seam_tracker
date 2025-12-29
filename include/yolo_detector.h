#ifndef YOLO_DETECTOR_H
#define YOLO_DETECTOR_H

#include <string>
#include <vector>
#include <memory>
#include <opencv2/opencv.hpp>
#include <NvInfer.h>

/**
 * @brief 检测结果结构体
 * 
 * 包含了检测到的目标的类别ID、置信度、边界框坐标以及是否有效标志。
 */
struct DetectionResult {
    int class_id;       // 类别ID
    float confidence;   // 置信度
    cv::Rect box;       // 边界框 (x, y, w, h)
    bool isValid;       // 是否检测到有效目标
};

/**
 * @brief TensorRT 日志记录器
 * 
 * 用于捕获 TensorRT 运行时的日志信息，包括警告、错误和信息。
 */
class TRTLogger;

/**
 * @brief YOLO 检测器类
 * 用于加载 TensorRT 引擎文件，执行推理并返回检测结果。
 */
class YoloDetector {
private:
    /**
     * @brief Letterbox 预处理相关结构体和函数
     * 包含了缩放比例、填充量、新的无填充尺寸等信息，这些信息在推理前预处理时根据LetterBox算法计算得到，
     * 在后处理步骤中，根据这些参数将检测框坐标还原到原始图片坐标系。
     */
    struct ScaleParams {
        float r;             ///< 缩放比例
        float dw;            ///< 宽度方向的padding
        float dh;            ///< 高度方向的padding
        float new_w;         ///< 新的无填充宽度
        float new_h;         ///< 新的无填充高度
        bool flag;           ///< 标记是否有效
    };
public:
    /**
     * @brief 构造函数：传入 engine 文件路径
     * 
     * @param enginePath TensorRT 引擎文件路径
     */
    explicit YoloDetector(const std::string& enginePath);

    /**
     * @brief 析构函数：释放 GPU 资源
     */
    ~YoloDetector();

    /**
     * @brief 推理函数：传入图片，返回置信度最高的一个框
     * 
     * @param image 输入图片
     * @param confThreshold 置信度阈值，默认 0.25
     * @return DetectionResult 检测结果结构体
     */
    DetectionResult detect(const cv::Mat& image, float confThreshold = 0.25f);

private:
    /**
     * @brief 初始化 TensorRT 引擎
     * 
     * @param enginePath TensorRT 引擎文件路径
     */
    void initEngine(const std::string& enginePath);

    /**
     * @brief 预处理函数：将输入图片转换为模型输入格式
     * CPU端读取图像后，使用Letterbox，将图像resize到模型输入尺寸，
     * 然后将cv读取到的BGR数据转化到RGB数据，归一化到 [0, 1] 范围，最后将数据由OpenCV的HWC格式转化为Pytorch的CHW格式，
     * 复制到 GPU 内存。
     * @param image 传入的图像
     * @param gpu_input 指向 GPU 内存的指针，用于存储预处理后的输入
     * @param size 模型输入尺寸 (宽高)
     * @return ScaleParams 缩放参数结构体，包含缩放比例、填充量等信息
     */
    ScaleParams preprocess(const cv::Mat& image, float* gpu_input, const cv::Size& size);

    /**
     * @brief 后处理函数：将模型输出转换为检测结果
     * @details TODO: 然后在CPU上遍历若干个锚框，筛选置信度，并执行NMS处理，处理完毕后，用LetterBox逆变换还原
     * @param cpu_output 指向 CPU 内存的向量，存储模型输出
     * @param confThreshold 置信度阈值
     * @return DetectionResult 检测结果结构体
     */
    DetectionResult postprocess(const std::vector<float> & cpu_output, float confThreshold, const ScaleParams & params);

private:
    // TensorRT 核心组件智能指针
    std::unique_ptr<TRTLogger> m_logger;                    ///< TensorRT 日志记录器
    std::unique_ptr<nvinfer1::IRuntime> m_runtime;          ///< TensorRT 运行时
    std::unique_ptr<nvinfer1::ICudaEngine> m_engine;        ///< TensorRT 执行引擎
    std::unique_ptr<nvinfer1::IExecutionContext> m_context; ///< TensorRT 执行上下文

    // CUDA 资源
    void* m_dInput = nullptr;                               ///< 指向 GPU 内存的指针，用于存储输入数据
    void* m_dOutput = nullptr;                              ///< 指向 GPU 内存的指针，用于存储输出数据
    void* m_cudaStream = nullptr;                           ///< 实际是 cudaStream_t

    // 模型参数
    const char* m_inputName = "images";                     ///< 模型输入层名称
    const char* m_outputName = "output0";                   ///< 模型输出层名称
    int m_inputW = 960;                                     ///< 模型输入宽度，加载后会自动获取
    int m_inputH = 960;                                     ///< 模型输入高度，加载后会自动获取
    int m_outputChannels = 0;                               ///< 模型输出通道数，加载后自动获取 (本项目应该为 5)
    int m_outputAnchors = 0;                                ///< 模型输出锚框数，加载后自动获取 (本项目应该为 18900)
    size_t m_inputSize = 0;                                 ///< 输入数据大小 (字节数)
    size_t m_outputSize = 0;                                ///< 输出数据大小 (字节数)

    //Host端优化：缓存Host端的输入和输出数据
    std::vector<float> m_hostBlob;                          ///< 用于存放 CHW 格式的 float 数据
    std::vector<float> m_cpuOutput;                         ///< 用于存放推理结果
};
#endif // YOLO_DETECTOR_H
