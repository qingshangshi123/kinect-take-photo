#include <k4a/k4a.hpp>
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <conio.h>

typedef pcl::PointXYZRGB PointType;

class AzureKinectCapture {
public:
    AzureKinectCapture() {
        device_count = k4a::device::get_installed_count();
        if (device_count == 0) {
            throw std::runtime_error("Azure Kinect device not found");
        }
        
        std::cout << "Found " << device_count << " Azure Kinect device(s)" << std::endl;
        
        device = k4a::device::open(0);
        
        k4a_device_configuration_t config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
        config.camera_fps = K4A_FRAMES_PER_SECOND_30;
        config.color_format = K4A_IMAGE_FORMAT_COLOR_BGRA32;
        config.color_resolution = K4A_COLOR_RESOLUTION_720P;
        config.depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;
        config.synchronized_images_only = true;
        
        device.start_cameras(&config);
        
        std::cout << "Azure Kinect started" << std::endl;
        
        calibration = device.get_calibration(config.depth_mode, config.color_resolution);
        transformation = k4a::transformation(calibration);
    }
    
    ~AzureKinectCapture() {
        if (device.is_valid()) {
            device.stop_cameras();
            device.close();
        }
    }
    
    pcl::PointCloud<PointType>::Ptr capturePointCloud() {
        k4a::capture capture;
        
        if (!device.get_capture(&capture, std::chrono::milliseconds(1000))) {
            return nullptr;
        }
        
        k4a::image depth_image = capture.get_depth_image();
        k4a::image color_image = capture.get_color_image();
        
        if (!depth_image || !color_image) {
            std::cerr << "Failed to get images" << std::endl;
            return nullptr;
        }
        
        int depth_width = depth_image.get_width_pixels();
        int depth_height = depth_image.get_height_pixels();
        
        pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>);
        cloud->width = depth_width;
        cloud->height = depth_height;
        cloud->is_dense = false;
        cloud->resize(depth_width * depth_height);
        
        k4a::image transformed_color_image = k4a::image::create(
            K4A_IMAGE_FORMAT_COLOR_BGRA32,
            depth_width,
            depth_height,
            depth_width * 4 * (int)sizeof(uint8_t)
        );
        
        transformation.color_image_to_depth_camera(depth_image, color_image, &transformed_color_image);
        
        uint16_t* depth_data = (uint16_t*)depth_image.get_buffer();
        uint8_t* color_data = (uint8_t*)transformed_color_image.get_buffer();
        
        int point_index = 0;
        for (int y = 0; y < depth_height; y++) {
            for (int x = 0; x < depth_width; x++) {
                int depth_index = y * depth_width + x;
                uint16_t depth_value = depth_data[depth_index];
                
                if (depth_value == 0 || depth_value >= 65534) {
                    cloud->points[point_index].x = NAN;
                    cloud->points[point_index].y = NAN;
                    cloud->points[point_index].z = NAN;
                    cloud->points[point_index].r = 0;
                    cloud->points[point_index].g = 0;
                    cloud->points[point_index].b = 0;
                } else {
                    k4a_float2_t point_2d;
                    point_2d.xy.x = (float)x;
                    point_2d.xy.y = (float)y;
                    
                    k4a_float3_t point_3d;
                    int valid;
                    k4a_calibration_2d_to_3d(
                        &calibration,
                        &point_2d,
                        (float)depth_value / 1000.0f,
                        K4A_CALIBRATION_TYPE_DEPTH,
                        K4A_CALIBRATION_TYPE_DEPTH,
                        &point_3d,
                        &valid
                    );
                    
                    if (valid) {
                        cloud->points[point_index].x = point_3d.xyz.x;
                        cloud->points[point_index].y = point_3d.xyz.y;
                        cloud->points[point_index].z = point_3d.xyz.z;
                        
                        int color_index = depth_index * 4;
                        cloud->points[point_index].b = color_data[color_index + 0];
                        cloud->points[point_index].g = color_data[color_index + 1];
                        cloud->points[point_index].r = color_data[color_index + 2];
                    } else {
                        cloud->points[point_index].x = NAN;
                        cloud->points[point_index].y = NAN;
                        cloud->points[point_index].z = NAN;
                        cloud->points[point_index].r = 0;
                        cloud->points[point_index].g = 0;
                        cloud->points[point_index].b = 0;
                    }
                }
                point_index++;
            }
        }
        
        return cloud;
    }
    
    void savePointCloud(const std::string& filename) {
        auto cloud = capturePointCloud();
        if (cloud && !cloud->empty()) {
            if (pcl::io::savePCDFileASCII(filename, *cloud) == 0) {
                std::cout << "Point cloud saved: " << filename << std::endl;
                std::cout << "Total points: " << cloud->size() << std::endl;
                
                int valid_points = 0;
                for (const auto& point : cloud->points) {
                    if (!std::isnan(point.x) && !std::isnan(point.y) && !std::isnan(point.z)) {
                        valid_points++;
                    }
                }
                std::cout << "Valid points: " << valid_points << std::endl;
            } else {
                std::cerr << "Failed to save point cloud" << std::endl;
            }
        } else {
            std::cerr << "Capture failed" << std::endl;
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
        std::cout << "Azure Kinect Point Cloud Capture" << std::endl;
        std::cout << "========================================" << std::endl;
        
        AzureKinectCapture capture;
        
        std::cout << std::endl;
        std::cout << "Usage:" << std::endl;
        std::cout << "  Press 'b' to save background (no object)" << std::endl;
        std::cout << "  Press 'c' to save current (with object)" << std::endl;
        std::cout << "  Press 'q' to quit" << std::endl;
        std::cout << std::endl;
        std::cout << "Save path: D:\\showmeeting\\station_ws\\takephoto\\data" << std::endl;
        std::cout << std::endl;
        std::cout << "Waiting for key press..." << std::endl;
        
        int frame_count = 0;
        
        while (true) {
            std::cout << "\r[Frame " << ++frame_count << "] Waiting for key..." << std::flush;
            
            auto cloud = capture.capturePointCloud();
            if (cloud && !cloud->empty()) {
                int valid_points = 0;
                for (const auto& point : cloud->points) {
                    if (!std::isnan(point.x) && !std::isnan(point.y) && !std::isnan(point.z)) {
                        valid_points++;
                    }
                }
                std::cout << "\r[Frame " << frame_count << "] Captured " << cloud->size() 
                         << " points, valid: " << valid_points << std::flush;
            }
            
            if (_kbhit()) {
                char key = _getch();
                
                if (key == 'b' || key == 'B') {
                    std::string bg_path = "D:\\showmeeting\\station_ws\\takephoto\\data\\background.pcd";
                    capture.savePointCloud(bg_path);
                    std::cout << std::endl;
                    std::cout << "Background saved, you can place object now" << std::endl;
                } else if (key == 'c' || key == 'C') {
                    std::string cur_path = "D:\\showmeeting\\station_ws\\takephoto\\data\\current.pcd";
                    capture.savePointCloud(cur_path);
                    std::cout << std::endl;
                    std::cout << "Current saved, you can run object detection now" << std::endl;
                } else if (key == 'q' || key == 'Q') {
                    std::cout << std::endl;
                    std::cout << "Exiting..." << std::endl;
                    break;
                }
            }
        }
        
        std::cout << std::endl;
        std::cout << "========================================" << std::endl;
        std::cout << "Program exited normally" << std::endl;
        std::cout << "========================================" << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << std::endl;
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }
    
    return 0;
}