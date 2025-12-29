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

    # 这里设置为Release模式时，不链接msvcrt.lib，否则会导致链接错误
    set(CMAKE_EXE_LINKER_FLAGS_RELEASE "${CMAKE_EXE_LINKER_FLAGS_RELEASE} /DEBUG /OPT:REF /OPT:ICF")
    set(CMAKE_EXE_LINKER_FLAGS_DEBUG "${CMAKE_EXE_LINKER_FLAGS_DEBUG} /DEBUG /OPT:REF /OPT:ICF")
endif()

# 增加cmake模块路径
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

set(ALL_LIBS)

# PCL 库
find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS}) # PCL的若干宏，包括16字节的内存对齐等宏，如果不加这些宏定义，会导致堆损坏
list(APPEND ALL_LIBS ${PCL_LIBRARIES})

# OpenCV 库
find_package(OpenCV REQUIRED)
if(NOT OpenCV_INCLUDE_DIRS)
    set(OpenCV_INCLUDE_DIRS "${OpenCV_DIR}/include")
endif()
include_directories(${OpenCV_INCLUDE_DIRS})
list(APPEND ALL_LIBS ${OpenCV_LIBRARIES})

# CUDA库和TensorRT库
find_package(CUDAToolkit REQUIRED)
set(TRT_DIR "D:\\Program Files\\NVIDIA GPU Computing Toolkit\\CUDA\\v12.4")
include_directories(${TRT_DIR}/include)

enable_language(CUDA)
set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS};-std=c++17;-g;-G;-gencode;arch=compute_75;code=sm_75)
include_directories(${CUDA_INCLUDE_DIRS})
include_directories(${TRT_DIR}/include)
link_directories(${TRT_DIR}/lib)

# realSense2 库
set(realsense2_DIR "D:/Program Files/realsense_md/lib/cmake/realsense2")
find_package(realsense2 REQUIRED)

# 这里realsense2有两种情况，因此要分情况讨论：
# 1. 导入目标（realsense2::realsense2）
# 2. 传统库变量（realsense2_LIBRARIES)
if(TARGET realsense2::realsense2)
    message(STATUS "Found imported target: realsense2::realsense2")
    # 获取目标的属性
    get_target_property(RS2_INCLUDE_DIRS realsense2::realsense2 INTERFACE_INCLUDE_DIRECTORIES)
    message(STATUS "Target include dirs: ${RS2_INCLUDE_DIRS}")
    include_directories(${RS2_INCLUDE_DIRS})
    set(RS2_LIB realsense2::realsense2)
else()
    message(STATUS "Using traditional library variables for realsense2")
    include_directories(${realsense2_INCLUDE_DIRS})
    set(RS2_LIB ${realsense2_LIBRARIES})
endif()
# find_package(realsense2 REQUIRED)

# 输出路径
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/bin)
include_directories(${PROJECT_SOURCE_DIR}/include)
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")
add_compile_options("$<$<C_COMPILER_ID:MSVC>:/utf-8>")

add_subdirectory(${PROJECT_SOURCE_DIR}/src)
add_subdirectory(${PROJECT_SOURCE_DIR}/test)
