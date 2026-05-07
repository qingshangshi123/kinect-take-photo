# Azure Kinect SDK 点云获取完整指南

## 📊 Azure Kinect SDK 概览

### SDK信息
- **版本**: v1.4.2
- **安装位置**: C:\Program Files\Azure Kinect SDK v1.4.2
- **官方文档**: https://github.com/microsoft/Azure-Kinect-Sensor-SDK/
- **支持的硬件**: Azure Kinect DK

### 功能特性
- ✅ 深度图像采集 (64x576 / 512x512)
- ✅ RGB图像采集 (1280x720 / 1920x1080)
- ✅ 点云生成 (3D坐标 + RGB颜色)
- ✅ 同步多相机支持
- ✅ IMU数据支持
- ✅ 身体跟踪支持

## 🔧 环境配置

### 检查SDK安装

```powershell
# 检查Azure Kinect SDK安装目录
ls "C:\Program Files\Azure Kinect SDK v1.4.2"

# 应该看到以下目录：
# - bin (可执行文件和DLL)
# - include (头文件)
# - lib (库文件)
# - tools (工具)
```

### 环境变量

```powershell
# Azure Kinect SDK应该已经自动配置
# 检查环境变量
$env:AZURE_KINECT_SDK = "C:\Program Files\Azure Kinect SDK v1.4.2"

# 添加到PATH（如果未自动配置）
$env:PATH += ";C:\Program Files\Azure Kinect SDK v1.4.2\bin"
```

## 💻 获取点云的代码实现

### 方法一：使用SDK内置的transformation API（推荐）

**azure_kinect_capture.cpp**:

```cpp
#include <k4a/k4a.hpp>
#include <k4a/k4a.hpp>
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

// 定义带颜色的点云类型
typedef pcl::PointXYZRGB PointType;

class AzureKinectCapture {
public:
    AzureKinectCapture() {
        // 打开设备
        device_count = k4a::device::get_installed_count();
        if (device_count == 0) {
            throw std::runtime_error("未找到Azure Kinect设备");
        }
        
        std::cout << "找到 " << device_count << " 个Azure Kinect设备" << std::endl;
        
        // 打开第一个设备
        device = k4a::device::open(0);
        
        // 配置相机
        k4a_device_configuration_t config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
        config.camera_fps = K4A_FRAMES_PER_SECOND_30;
        config.depth_format = K4A_IMAGE_FORMAT_DEPTH16;
        config.color_format = K4A_IMAGE_FORMAT_COLOR_BGRA32;
        config.color_resolution = K4A_COLOR_RESOLUTION_720P;
        config.depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;
        config.synchronized_images_only = true;
        
        device.start_cameras(&config);
        
        std::cout << "Azure Kinect已启动" << std::endl;
        
        // 获取校准信息
        calibration = device.get_calibration(config.depth_mode, config.color_resolution);
        transformation = k4a::transformation(calibration);
    }
    
    ~AzureKinectCapture() {
        if (device.is_valid()) {
            device.stop_cameras();
            device.close();
        }
    }
    
    // 捕获一帧点云
    pcl::PointCloud<PointType>::Ptr capturePointCloud() {
        // 获取捕获
        k4a_capture_t capture;
        device.get_capture(&capture, std::chrono::milliseconds(1000));
        
        if (!capture) {
            return nullptr;
        }
        
        // 获取深度图像和颜色图像
        k4a_image_t depth_image = k4a_capture_get_depth_image(capture);
        k4a_image_t color_image = k4a_capture_get_color_image(capture);
        
        if (!depth_image || !color_image) {
            if (depth_image) k4a_image_release(depth_image);
            if (color_image) k4a_image_release(color_image);
            k4a_capture_release(capture);
            return nullptr;
        }
        
        // 创建点云
        pcl::PointCloud<PointType>::Ptr pointcloud(new pcl::PointCloud<PointType>);
        
        // 获取图像尺寸
        int depth_width = k4a_image_get_width_pixels(depth_image);
        int depth_height = k4a_image_get_height_pixels(depth_image);
        int color_width = k4a_image_get_width_pixels(color_image);
        int color_height = k4a_image_get_height_pixels(color_image);
        
        pointcloud->width = depth_width;
        pointcloud->height = depth_height;
        pointcloud->is_dense = false;
        pointcloud->resize(depth_width * depth_height);
        
        // 创建变换后的点云图像
        k4a_image_t transformed_color_image = NULL;
        k4a_image_create(K4A_IMAGE_FORMAT_COLOR_BGRA32,
                        depth_width,
                        depth_height,
                        depth_width * 4 * (int)sizeof(uint8_t),
                        &transformed_color_image);
        
        // 变换颜色图像到深度图像空间
        transformation.color_2d_to_depth_2d(depth_image, color_image, transformed_color_image);
        
        // 获取数据指针
        uint16_t* depth_data = (uint16_t*)k4a_image_get_buffer(depth_image);
        uint8_t* color_data = (uint8_t*)k4a_image_get_buffer(transformed_color_image);
        
        // 填充点云
        int point_index = 0;
        for (int y = 0; y < depth_height; y++) {
            for (int x = 0; x < depth_width; x++) {
                uint16_t depth_value = depth_data[y * depth_width + x];
                
                if (depth_value == 0 || depth_value >= 65534) {
                    // 无效深度值
                    pointcloud->points[point_index].x = NAN;
                    pointcloud->points[point_index].y = NAN;
                    pointcloud->points[point_index].z = NAN;
                    pointcloud->points[point_index].r = 0;
                    pointcloud->points[point_index].g = 0;
                    pointcloud->points[point_index].b = 0;
                } else {
                    // 计算点云坐标
                    k4a_float3_t point_3d;
                    k4a_2d_to_3d(calibration,
                               (float)x, (float)y,
                               (float)depth_value / 1000.0f,  // 转换为米
                               K4A_CALIBRATION_TYPE_DEPTH,
                               K4A_CALIBRATION_TYPE_DEPTH,
                               &point_3d);
                    
                    pointcloud->points[point_index].x = point_3d.xyz.x;
                    pointcloud->points[point_index].y = point_3d.xyz.y;
                    pointcloud->points[point_index].z = point_3d.xyz.z;
                    
                    // 获取对应位置的颜色
                    int color_index = (y * depth_width + x) * 4;
                    pointcloud->points[point_index].b = color_data[color_index + 0];
                    pointcloud->points[point_index].g = color_data[color_index + 1];
                    pointcloud->points[point_index].r = color_data[color_index + 2];
                }
                point_index++;
            }
        }
        
        // 释放资源
        k4a_image_release(depth_image);
        k4a_image_release(color_image);
        k4a_image_release(transformed_color_image);
        k4a_capture_release(capture);
        
        return pointcloud;
    }
    
    // 保存点云到PCD文件
    void savePointCloud(const std::string& filename) {
        auto cloud = capturePointCloud();
        if (cloud && !cloud->empty()) {
            pcl::io::savePCDFileASCII(filename, *cloud);
            std::cout << "点云已保存: " << filename << std::endl;
            std::cout << "点云大小: " << cloud->size() << " 点" << std::endl;
        } else {
            std::cerr << "捕获失败" << std::endl;
        }
    }

private:
    k4a::device device;
    k4a_calibration_t calibration;
    k4a::transformation transformation;
    int device_count;
};

int main() {
    try {
        std::cout << "========================================" << std::endl;
        std::cout << "Azure Kinect 点云采集程序" << std::endl;
        std::cout << "========================================" << std::endl;
        
        AzureKinectCapture capture;
        
        std::cout << "\n使用方法:" << std::endl;
        std::cout << "  按 's' 保存当前帧点云" << std::endl;
        std::cout << "  按 'b' 保存背景点云 (无物体)" << std::endl;
        std::cout << "  按 'c' 保存当前点云 (有物体)" << std::endl;
        std::cout << "  按 'q' 退出" << std::endl;
        std::cout << std::endl;
        
        int frame_count = 0;
        
        while (true) {
            std::cout << "[帧 " << ++frame_count << "] 按键操作..." << std::endl;
            
            // 自动捕获并显示状态
            auto cloud = capture.capturePointCloud();
            if (cloud) {
                std::cout << "  捕获到 " << cloud->size() << " 点" << std::endl;
                
                // 统计有效点数
                int valid_points = 0;
                for (const auto& point : cloud->points) {
                    if (!std::isnan(point.x) && !std::isnan(point.y) && !std::isnan(point.z)) {
                        valid_points++;
                    }
                }
                std::cout << "  有效点数: " << valid_points << std::endl;
            }
            
            // 模拟按键操作（实际使用时替换为真实按键）
            std::cout << "\n等待输入: ";
            char key;
            std::cin >> key;
            
            if (key == 's' || key == 'S') {
                std::string filename = "capture_" + std::to_string(frame_count) + ".pcd";
                capture.savePointCloud(filename);
            } else if (key == 'b' || key == 'B') {
                capture.savePointCloud("background.pcd");
                std::cout << "背景已保存，可放置物体了" << std::endl;
            } else if (key == 'c' || key == 'C') {
                capture.savePointCloud("current.pcd");
                std::cout << "当前点云已保存，可运行物体检测了" << std::endl;
            } else if (key == 'q' || key == 'Q') {
                break;
            }
            
            std::cout << std::endl;
        }
        
        std::cout << "程序退出" << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "错误: " << e.what() << std::endl;
        return -1;
    }
    
    return 0;
}
```

### 方法二：使用Open3D库（简化版）

**azure_kinect_open3d.cpp**:

```cpp
#include <Open3D/Open3D.h>
#include <k4a/k4a.hpp>
#include <iostream>

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "Azure Kinect + Open3D 点云采集" << std::endl;
    std::cout << "========================================" << std::endl;
    
    // 打开设备
    auto device = open3d::azure::KinectAzureDK::MakeAzureKinectDevice();
    
    if (!device) {
        std::cerr << "无法打开Azure Kinect设备" << std::endl;
        return -1;
    }
    
    std::cout << "Azure Kinect已连接" << std::endl;
    
    // 配置
    device->StartCapture(open3d::azure::CaptureConfiguration {
        .camera_fps = open3d::azure::FPS_30,
        .depth_mode = open3d::azure::DepthMode::NFOV_2X2BINNED,
        .color_format = open3d::azure::ColorFormat::BGRA32,
        .color_resolution = open3d::azure::ColorResolution::HD720,
        .synchronized_images_only = true,
        .enable_record = false,
        .enable_depth_歪曲_correction = true
    });
    
    std::cout << "开始采集，按q退出..." << std::endl;
    
    int frame_count = 0;
    while (true) {
        auto frame = device->CaptureFrame();
        
        if (frame == nullptr) {
            std::cerr << "捕获失败" << std::endl;
            continue;
        }
        
        std::cout << "\r[帧 " << ++frame_count << "] 捕获成功..." << std::flush;
        
        // 获取点云
        if (frame->depth_frame_ && frame->color_frame_) {
            auto pointcloud = frame->depth_frame_->CreatePointCloud();
            
            // 保存点云
            if (pointcloud) {
                std::string filename = "capture_" + std::to_string(frame_count) + ".ply";
                open3d::io::WritePointCloud(filename, *pointcloud);
                std::cout << "\r已保存: " << filename << std::endl;
            }
        }
        
        // 检查按键
        if (_kbhit()) {
            char key = _getch();
            if (key == 'q' || key == 'Q') {
                break;
            }
        }
    }
    
    device->StopCapture();
    std::cout << "\n程序退出" << std::endl;
    
    return 0;
}
```

## 🔧 CMakeLists.txt 配置

```cmake
cmake_minimum_required(VERSION 3.10)
project(AzureKinectCapture)

# 设置C++标准
set(CMAKE_CXX_STANDARD 11)
add_definitions(-D_USE_MATH_DEFINES)

# 查找Azure Kinect SDK
find_path(K4A_INCLUDE_DIR k4a/k4a.hpp
    PATHS "C:/Program Files/Azure Kinect SDK v1.4.2/include"
    NO_DEFAULT_PATH
)

find_library(K4A_LIBRARY k4a
    PATHS "C:/Program Files/Azure Kinect SDK v1.4.2/lib"
    NO_DEFAULT_PATH
)

if(NOT K4A_INCLUDE_DIR)
    message(FATAL_ERROR "Azure Kinect SDK未找到")
endif()

if(NOT K4A_LIBRARY)
    message(FATAL_ERROR "Azure Kinect库未找到")
endif()

message(STATUS "Azure Kinect SDK: ${K4A_INCLUDE_DIR}")

# 查找PCL
find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# 包含目录
include_directories(
    ${CMAKE_SOURCE_DIR}
    ${K4A_INCLUDE_DIR}
    ${PCL_INCLUDE_DIRS}
)

# 创建可执行文件
add_executable(azure_kinect_capture 
    src/azure_kinect_capture.cpp
)

# 链接库
target_link_libraries(azure_kinect_capture
    ${K4A_LIBRARY}
    ${PCL_LIBRARIES}
)
```

## 🚀 快速使用指南

### 步骤1：编译程序

```powershell
# 创建构建目录
mkdir azure_build
cd azure_build

# 配置CMake
cmake .. -G "Visual Studio 17 2022" -A x64

# 编译
cmake --build . --config Release -j 8
```

### 步骤2：采集点云

```powershell
# 运行程序
cd Release
.\azure_kinect_capture.exe

# 按 'b' 保存背景点云
# 按 'c' 保存当前点云（放置物体后）
# 按 'q' 退出
```

### 步骤3：运行物体检测

```powershell
# 返回物体检测项目目录
cd d:\showmeeting\station_ws\object_position_detector

# 运行物体位置检测
.\output\object_position_detector.exe background.pcd current.pcd
```

## 📊 深度模式对比

| 模式 | 分辨率 | 视野 | 范围 | 推荐场景 |
|------|--------|------|------|----------|
| NFOV_2X2BINNED | 320x288 | 窄 | 0.5-3.86m | 近距离物体检测 |
| NFOV_UNBINNED | 640x576 | 窄 | 0.5-3.86m | 高精度近距离 |
| WFOV_2X2BINNED | 512x512 | 宽 | 0.25-2.88m | 宽视野 |
| WFOV_UNBINNED | 1024x1024 | 宽 | 0.25-2.88m | 高精度宽视野 |

## 🎯 与物体检测项目集成

### 修改数据采集流程

1. **使用Azure Kinect采集数据**
   ```powershell
   .\azure_kinect_capture.exe
   ```

2. **生成PCD文件**
   - background.pcd
   - current.pcd

3. **运行物体检测**
   ```powershell
   .\object_position_detector.exe background.pcd current.pcd
   ```

### 参数调整

由于Azure Kinect和Kinect v2的深度范围略有不同，需要调整参数：

**工作区域边界** (在main.cpp中):
```cpp
// Azure Kinect NFOV_UNBINNED模式的有效范围
std::vector<double> condition_bounds = {
    -0.86, -0.41,   // X轴范围 (米)
    0.05, 0.43,     // Y轴范围 (米)
    -0.05, 0.17     // Z轴范围 (米)
};
```

## 🐛 常见问题解决

### 问题1：找不到k4a.hpp

**解决方案**:
```powershell
# 检查SDK安装路径
ls "C:\Program Files\Azure Kinect SDK v1.4.2\include"

# 确保路径正确
```

### 问题2：运行时缺少DLL

**解决方案**:
```powershell
# 将SDK的bin目录添加到PATH
$env:PATH += ";C:\Program Files\Azure Kinect SDK v1.4.2\bin"

# 或者复制DLL到可执行文件目录
copy "C:\Program Files\Azure Kinect SDK v1.4.2\bin\k4a.dll" .\
```

### 问题3：设备未找到

**检查清单**:
1. ✅ Azure Kinect DK已连接USB 3.0
2. ✅ 电源已连接
3. ✅ USB驱动已安装
4. ✅ 没有其他程序占用设备

### 问题4：深度图像全黑

**可能原因**:
1. 环境光线过强或过弱
2. 物体超出深度范围
3. 镜头被遮挡

**解决方案**:
```cpp
// 尝试不同的深度模式
config.depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;
// 或
config.depth_mode = K4A_DEPTH_MODE_WFOV_2X2BINNED;
```

## 📈 性能优化

### 1. 异步捕获

```cpp
// 使用后台线程捕获
std::thread capture_thread([&]() {
    while (running) {
        auto cloud = capture.capturePointCloud();
        if (cloud) {
            std::lock_guard<std::mutex> lock(queue_mutex);
            pointcloud_queue.push(cloud);
        }
    }
});
capture_thread.detach();
```

### 2. 点云降采样

```cpp
#include <pcl/filters/voxel_grid.h>

pcl::VoxelGrid<pcl::PointXYZRGB> sor;
sor.setInputCloud(cloud);
sor.setLeafSize(0.005f, 0.005f, 0.005f);  // 5mm体素
sor.filter(*downsampled_cloud);
```

### 3. ROI滤波

```cpp
// 仅保留工作区域内的点
pcl::PassThrough<pcl::PointXYZRGB> pass;
pass.setInputCloud(cloud);
pass.setFilterFieldName("z");
pass.setFilterLimits(0.0, 1.5);  // Z轴范围 0-1.5米
pass.filter(*filtered_cloud);
```

## 🎯 推荐工作流程

### 完整物体检测流程

1. **设备准备**
   - 连接Azure Kinect DK
   - 安装SDK驱动
   - 确认设备正常工作

2. **背景采集**
   ```powershell
   .\azure_kinect_capture.exe
   # 按 'b' 保存背景
   ```

3. **物体放置**
   - 在相机视野内放置物体
   - 确保物体在工作区域内

4. **当前点云采集**
   ```
   按 'c' 保存当前点云
   ```

5. **物体检测**
   ```powershell
   .\object_position_detector.exe background.pcd current.pcd
   ```

6. **结果分析**
   - 查看输出位置信息
   - 检查点云质量
   - 调整参数优化结果

## 📞 资源链接

- Azure Kinect SDK官方文档: https://microsoft.github.io/Azure-Kinect-Sensor-SDK/
- GitHub仓库: https://github.com/microsoft/Azure-Kinect-Sensor-SDK/
- PCL点云库: https://pointclouds.org/
- Open3D库: http://www.open3d.org/

---

**重要提示**: Azure Kinect SDK完全支持Windows，可以直接用于物体位置检测项目。配合PCL可以实现高质量的点云采集和处理。