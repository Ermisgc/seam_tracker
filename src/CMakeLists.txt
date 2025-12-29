add_library(stker pc_generator.cpp
                        weld_extractor.cpp
                        yolo_detector.cpp)
target_link_libraries(stker nvinfer_10 nvonnxparser_10 CUDA::cudart ${ALL_LIBS})

add_library(rsdriver realsense_driver.cpp)
target_link_libraries(rsdriver ${RS2_LIB} ${OpenCV_LIBRARIES})

# 主程序
add_executable(${PROJECT_NAME} main.cpp)
target_link_libraries(${PROJECT_NAME} stker rsdriver ${ALL_LIBS})
