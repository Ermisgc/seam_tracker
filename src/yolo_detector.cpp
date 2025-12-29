#include "yolo_detector.h"
#include <fstream>
#include <iostream>
#include <cuda_runtime_api.h>

class TRTLogger : public nvinfer1::ILogger {
    void log(Severity severity, const char* msg) noexcept override {
        // 只打印警告和错误，避免刷屏
        if (severity <= Severity::kINFO)
            std::cout << "[TRT] " << msg << std::endl;
    }
};

/**
 * @brief 辅助函数，限定在本文件作用域内，获取文件大小
 * 
 * @param file 输入文件流引用
 * @return size_t 文件大小 (字节数)
 */
static inline size_t getFileSize(std::ifstream& file) {
    file.seekg(0, file.end);
    size_t size = file.tellg();
    file.seekg(0, file.beg);
    return size;
}


YoloDetector::YoloDetector(const std::string& enginePath) {
    m_logger = std::make_unique<TRTLogger>();
    initEngine(enginePath);
}

YoloDetector::~YoloDetector() {
    // 释放 CUDA 内存
    if (m_dInput) cudaFree(m_dInput);
    if (m_dOutput) cudaFree(m_dOutput);
    if (m_cudaStream) cudaStreamDestroy((cudaStream_t)m_cudaStream);
}

void YoloDetector::initEngine(const std::string& enginePath) {
    using nvinfer1::ILogger;
    // 1. 读取文件
    std::cout << "[INFO] Loading engine from: " << enginePath << std::endl;
    std::ifstream file(enginePath, std::ios::binary);
    if (!file.good()) {
        throw std::runtime_error("Error: Can't read engine file: " + enginePath);
    }
    size_t size = getFileSize(file);
    // 读取文件内容到内存
    std::cout << "[INFO] Engine file size: " << size << " bytes" << std::endl;
    std::vector<char> engineData(size);
    file.read(engineData.data(), size);
    file.close();

    // 2. 反序列化 Engine
    std::cout << "[INFO] Deserializing engine..." << std::endl;
    m_runtime.reset(nvinfer1::createInferRuntime(*m_logger));
    m_engine.reset(m_runtime->deserializeCudaEngine(engineData.data(), size));
    m_context.reset(m_engine->createExecutionContext());

    // 3. 获取维度信息 (假设 BatchSize = 1)
    m_inputName = m_engine->getIOTensorName(0);
    m_outputName = m_engine->getIOTensorName(1);

    auto inDims = m_engine->getTensorShape(m_inputName);
    m_inputH = inDims.d[2];
    m_inputW = inDims.d[3];
    std::cout << "[INFO] Input tensor name: " << m_inputName << std::endl;
    std::cout << "[INFO] Input tensor shape: " + std::to_string(inDims.d[0]) + ", " +
                                            std::to_string(inDims.d[1]) + ", " +
                                            std::to_string(inDims.d[2]) + ", " +
                                            std::to_string(inDims.d[3]) << std::endl;

    auto outDims = m_engine->getTensorShape(m_outputName);
    std::cout << "[INFO] Output tensor name: " << m_outputName << std::endl;
    std::cout << "[INFO] Output tensor shape: " + std::to_string(outDims.d[0]) + ", " +
                                            std::to_string(outDims.d[1]) + ", " +
                                            std::to_string(outDims.d[2]) << std::endl;

    m_outputChannels = outDims.d[1]; // 4 (box) + 80 (classes)
    m_outputAnchors = outDims.d[2];

    // 4. 计算显存大小
    m_inputSize = 1 * 3 * m_inputH * m_inputW * sizeof(float);
    m_outputSize = 1 * m_outputChannels * m_outputAnchors * sizeof(float);

    // 预分配 Host 内存，用于优化内存分配
    m_hostBlob.resize(3 * m_inputH * m_inputW);
    m_cpuOutput.resize(m_outputChannels * m_outputAnchors);

    // 5. 分配 GPU 内存
    cudaMalloc(&m_dInput, m_inputSize);
    cudaMalloc(&m_dOutput, m_outputSize);
    cudaStreamCreate((cudaStream_t*)&m_cudaStream);

    // 绑定张量地址
    m_context->setInputTensorAddress(m_inputName, m_dInput);
    m_context->setTensorAddress(m_outputName, m_dOutput);

    std::cout << "[DEBUG] Input Type: " << (int)m_engine->getTensorDataType(m_inputName) << " (0=Float, 1=Half)" << std::endl;
    std::cout << "[DEBUG] Output Type: " << (int)m_engine->getTensorDataType(m_outputName) << " (0=Float, 1=Half)" << std::endl;
}

YoloDetector::ScaleParams YoloDetector::preprocess(const cv::Mat& image, float* gpu_input, const cv::Size& size){
    //1. LetterBox Resize
    int ori_h = image.rows;
    int ori_w = image.cols;
    int targetW = size.width;
    int targetH = size.height;

    //先将原图按同一比例缩放
    float scale = std::min((float)targetW / ori_w, (float)targetH / ori_h);
    int new_w = (int)round(ori_w * scale);
    int new_h = (int)round(ori_h * scale);
    cv::Mat resized;
    
    if (ori_w != new_w || ori_h != new_h) cv::resize(image, resized, cv::Size(new_w, new_h));
    else resized = image;

    //计算填充量
    int dw = targetW - new_w;
    int dh = targetH - new_h;

    // 居中填充（两边各填一半）
    dw /= 2;
    dh /= 2;

    // 记录参数用于后续坐标还原
    ScaleParams params;
    params.r = scale;
    params.dw = (float)dw;
    params.dh = (float)dh;
    params.new_w = (float)new_w;
    params.new_h = (float)new_h;
    params.flag = true;
    
    //OpenCV的copyMakeBorder函数可以直接实现填充
    cv::copyMakeBorder(resized, resized, dh, targetH - new_h - dh, dw, targetW - new_w - dw, cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));

    //2. BGR to RGB
    cv::cvtColor(resized, resized, cv::COLOR_BGR2RGB);
    
    //3. Normalize to [0, 1]
    resized.convertTo(resized, CV_32F, 1.0 / 255.0);

    //4. HWC to CHW
    std::vector<cv::Mat> channels(3);   //R,G,B
    cv::split(resized, channels);
    int channelSize = targetH * targetW;
    // std::vector<float> chw_buffer(3 * channelSize);   ///直接放到Host端的缓存中
    std::memcpy(m_hostBlob.data(), channels[0].ptr<float>(), channels[0].total() * sizeof(float));  //拷贝R通道
    std::memcpy(m_hostBlob.data() + channels[0].total(), channels[1].ptr<float>(), channels[1].total() * sizeof(float));  //拷贝G通道
    std::memcpy(m_hostBlob.data() + channels[0].total() + channels[1].total(), channels[2].ptr<float>(), channels[2].total() * sizeof(float));  //拷贝B通道

    //5. 将数据复制到GPU当中
    cudaMemcpyAsync(gpu_input, m_hostBlob.data(), m_inputSize, cudaMemcpyHostToDevice, (cudaStream_t)m_cudaStream);
    return params;
}

DetectionResult YoloDetector::postprocess(const std::vector<float> & cpu_output, float confThreshold, const ScaleParams & params){
    DetectionResult result;
    result.isValid = false;
    result.confidence = -1.0f;

    int numAnchors = m_outputAnchors;
    int numChannels = m_outputChannels;

    const float * p_cx = cpu_output.data(); // 中心x坐标
    const float * p_cy = cpu_output.data() + numAnchors; // 中心y坐标
    const float * p_w = cpu_output.data() + 2 * numAnchors; // 宽度
    const float * p_h = cpu_output.data() + 3 * numAnchors; // 高度
    const float * p_conf = cpu_output.data() + 4 * numAnchors; // 置信度

    std::vector<cv::Rect> boxes;
    std::vector<float> confidences;
    std::vector<int> classIds;

    // 1. 分析结果，解映射框
    for(int i = 0;i < numAnchors; ++i){
        float score = p_conf[i];
        if(score < confThreshold) continue;  //小于置信度的直接忽略

        float cx = p_cx[i];
        float cy = p_cy[i];
        float w = p_w[i];
        float h = p_h[i];

        //LettorBox逆运算
        float left = cx - 0.5f * w;
        float top = cy - 0.5f * h;

        left -= params.dw;
        top -= params.dh;
        if(left < 0 || top < 0 || left + w > params.new_w || top + h > params.new_h) continue;

        // 坐标缩放回原图
        left /= params.r;
        top /= params.r;
        w /= params.r;
        h /= params.r;
        
        boxes.push_back(cv::Rect(left, top, w, h));
        confidences.push_back(score);
        classIds.push_back(0); // 假设只有一个类别
    }

    // 2. 非极大值抑制（NMS），讲道理，一条焊缝的时候并不需要用到这个NMS，但是为了今后的扩展，还是保留这个NMS
    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, confidences, confThreshold, 0.45f, indices);

    // 3. 选择置信度最高的框
    if (!indices.empty()) {
        // NMSBoxes 的结果通常不是按置信度排序的，为了保险起见，我们手动找最大值
        // 也可以直接取 indices[0] (通常是最大的，但不绝对)
        
        int bestIdx = -1;
        float maxConf = -1.0f;

        for (int idx : indices) {
            if (confidences[idx] > maxConf) {
                maxConf = confidences[idx];
                bestIdx = idx;
            }
        }
        std::cout << "[DEBUG] Max Score found: " << maxConf << " at index: " << bestIdx << std::endl;
        std::cout << "[DEBUG] Raw Box center: " << p_cx[bestIdx] << ", " << p_cy[bestIdx] << std::endl;
        if (bestIdx != -1) {
            result.isValid = true;
            result.confidence = confidences[bestIdx];
            result.box = boxes[bestIdx];
            result.class_id = classIds[bestIdx];
            
            // 额外的边界检查 (防止坐标超出原图范围)
            // 虽然不应该发生，但为了鲁棒性
            if (result.box.x < 0) result.box.x = 0;
            if (result.box.y < 0) result.box.y = 0;
        }
    }
    return result;
}

DetectionResult YoloDetector::detect(const cv::Mat& image, float confThreshold) {
    DetectionResult result;
    result.isValid = false;
    result.confidence = -1.0f;

    if (image.empty()){
        std::cerr << "[ERROR] Input image is empty!" << std::endl;
        return result;
    }

    // 1. 预处理并拷贝到 GPU
    ScaleParams params = preprocess(image, (float *)m_dInput, cv::Size(m_inputW, m_inputH));

    // 2. 推理
    if (!m_context->enqueueV3((cudaStream_t)m_cudaStream)) {
        std::cerr << "[ERROR] enqueueV3 failed!" << std::endl;
    }

    // 3. 拷贝结果回 CPU
    cudaMemcpyAsync(m_cpuOutput.data(), m_dOutput, m_outputSize, cudaMemcpyDeviceToHost, (cudaStream_t)m_cudaStream);
    
    cudaStreamSynchronize((cudaStream_t)m_cudaStream); // 同步等待流完成

    // 4. 返回后处理结果
    return postprocess(m_cpuOutput, confThreshold, params);
}
