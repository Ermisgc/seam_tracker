cmake_minimum_required(VERSION 3.10)
project(SeamTracker LANGUAGES CXX)

if(POLICY CMP0167)
    cmake_policy(SET CMP0167 NEW)
endif()

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE DEBUG)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
    # 启用 C++ 异常处理
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /Zi")
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /O1")
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /Ob0")
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /Oy-")
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /EHsc")  # 展开异常处理语义
    set(CMAKE_EXE_LINKER_FLAGS_RELEASE "${CMAKE_EXE_LINKER_FLAGS_RELEASE} /DEBUG /OPT:REF /OPT:ICF")
endif()

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/lib)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/bin)

# 增加cmake模块路径
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

# 配置第三方库
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(CUDAToolkit REQUIRED)

set(TRT_DIR "D:\\Program Files\\NVIDIA GPU Computing Toolkit\\CUDA\\v12.4")
include_directories(${TRT_DIR}/include)

set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS};-std=c++17;-g;-G;-gencode;arch=compute_75;code=sm_75)
enable_language(CUDA)
include_directories(${CUDA_INCLUDE_DIRS})

link_directories(${TRT_DIR}/lib)

# set(realsense2_DIR "D:/Program Files/GitHub/librealsense/build")
# find_package(realsense2 REQUIRED)

include_directories(${PROJECT_SOURCE_DIR}/include)

if(NOT OpenCV_INCLUDE_DIRS)
    set(OpenCV_INCLUDE_DIRS "${OpenCV_DIR}/include")
endif()

include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PCL_INCLUDE_DIRS})
# include_directories(${realsense2_INCLUDE_DIRS})

# PCL的若干宏，包括16字节的内存对齐等宏，如果不加这些宏定义，会导致堆损坏
add_definitions(${PCL_DEFINITIONS}) 

set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

set(ALL_LIBS
    ${PCL_LIBRARIES}
    ${OpenCV_LIBRARIES}
    # ${realsense2_LIBRARIES}
)

add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")
add_compile_options("$<$<C_COMPILER_ID:MSVC>:/utf-8>")

add_subdirectory(${PROJECT_SOURCE_DIR}/src)
add_subdirectory(${PROJECT_SOURCE_DIR}/test)
