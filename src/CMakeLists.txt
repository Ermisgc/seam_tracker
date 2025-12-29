add_library(SeamTracker yolo_detector.cpp pc_generator.cpp weld_extractor.cpp)
target_link_libraries(SeamTracker nvinfer_10 nvonnxparser_10 CUDA::cudart ${ALL_LIBS})
