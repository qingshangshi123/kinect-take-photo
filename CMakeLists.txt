cmake_minimum_required(VERSION 3.10)
project(AzureKinectCapture)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
add_definitions(-D_USE_MATH_DEFINES)

# Azure Kinect SDK路径
set(AZURE_KINECT_SDK_ROOT "C:/Program Files/Azure Kinect SDK v1.4.2")

# 设置包含目录
set(K4A_INCLUDE_DIR "${AZURE_KINECT_SDK_ROOT}/sdk/include")

# 设置库目录
set(K4A_LIB_DIR "${AZURE_KINECT_SDK_ROOT}/sdk/windows-desktop/amd64/release/lib")
set(K4A_BIN_DIR "${AZURE_KINECT_SDK_ROOT}/sdk/windows-desktop/amd64/release/bin")

# 检查SDK是否存在
if(NOT EXISTS "${K4A_INCLUDE_DIR}")
    message(FATAL_ERROR "Azure Kinect SDK包含目录不存在: ${K4A_INCLUDE_DIR}")
endif()

if(NOT EXISTS "${K4A_LIB_DIR}")
    message(FATAL_ERROR "Azure Kinect SDK库目录不存在: ${K4A_LIB_DIR}")
endif()

message(STATUS "Azure Kinect SDK根目录: ${AZURE_KINECT_SDK_ROOT}")
message(STATUS "包含目录: ${K4A_INCLUDE_DIR}")
message(STATUS "库目录: ${K4A_LIB_DIR}")
message(STATUS "可执行目录: ${K4A_BIN_DIR}")

# 包含目录
include_directories(
    ${CMAKE_SOURCE_DIR}
    ${K4A_INCLUDE_DIR}
)

# 链接目录
link_directories(
    ${K4A_LIB_DIR}
)

# Find PCL - Use vcpkg for VS2022 compatibility
find_package(PCL REQUIRED)
if(PCL_FOUND)
    message(STATUS "PCL version: ${PCL_VERSION}")
    message(STATUS "PCL root: ${PCL_DIR}")
    include_directories(${PCL_INCLUDE_DIRS})
    link_directories(${PCL_LIBRARY_DIRS})
    add_definitions(${PCL_DEFINITIONS})
else()
    message(FATAL_ERROR "PCL not found!")
endif()

# Add Eigen3 include path for vcpkg
include_directories("D:/vcpkg/installed/x64-windows/include/eigen3")

# 定义库文件
set(K4A_LIBRARIES
    ${K4A_LIB_DIR}/k4a.lib
)

# 创建可执行文件
add_executable(azure_kinect_capture 
    src/azure_kinect_capture.cpp
)

# 链接库
target_link_libraries(azure_kinect_capture
    ${K4A_LIBRARIES}
    pcl_common
    pcl_io
    ${PCL_LIBRARIES}
)

# 复制DLL到输出目录
add_custom_command(TARGET azure_kinect_capture POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${K4A_BIN_DIR}"
        $<TARGET_FILE_DIR:azure_kinect_capture>
    COMMENT "Copying Azure Kinect DLLs to output directory"
)

# 创建输出目录
file(MAKE_DIRECTORY "${CMAKE_SOURCE_DIR}/output")

# 打印配置信息
message(STATUS "========================================")
message(STATUS "Azure Kinect Point Cloud Capture")
message(STATUS "========================================")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "Azure Kinect SDK: ${AZURE_KINECT_SDK_ROOT}")
message(STATUS "PCL: 不需要（仅采集点云）")
message(STATUS "========================================")