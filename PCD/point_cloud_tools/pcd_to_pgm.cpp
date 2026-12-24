#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <opencv2/opencv.hpp>
#include <vector>
#include <fstream>
 
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <opencv2/opencv.hpp>
#include <vector>
#include <fstream>
 
int main() {
    // 1. 加载静态点云（去除动态障碍后的点云，调整为从桌面加载）
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>("../scans_r_f.pcd", *cloud) == -1) {
        std::cerr << "错误：无法加载scans_r_f.pcd 文件！请检查文件是否存在" << std::endl;
        return -1;
    }
 
    // 2. 确定点云 x/y 坐标范围（用于计算地图尺寸）
    float min_x = FLT_MAX, max_x = FLT_MIN;
    float min_y = FLT_MAX, max_y = FLT_MIN;
    for (const auto& point : cloud->points) {
        min_x = std::min(min_x, point.x);
        max_x = std::max(max_x, point.x);
        min_y = std::min(min_y, point.y);
        max_y = std::max(max_y, point.y);
    }
 
    // 3. 设置地图分辨率（单位：米/像素，可根据需要调整）
    float resolution = 0.05;  // 5厘米/像素，数值越小地图越精细
    int width = static_cast<int>((max_x - min_x) / resolution) + 1;  // 地图宽度（像素）
    int height = static_cast<int>((max_y - min_y) / resolution) + 1; // 地图高度（像素）
 
    // 4. 创建占据栅格地图（0=空闲，255=有障碍物）
    cv::Mat map = cv::Mat::zeros(height, width, CV_8UC1);  // 初始化为黑色（空闲）
    for (const auto& point : cloud->points) {
        // 将点云坐标转换为地图像素坐标
        int x = static_cast<int>((point.x - min_x) / resolution);
        int y = static_cast<int>((point.y - min_y) / resolution);
        // 确保坐标在地图范围内
        if (x >= 0 && x < width && y >= 0 && y < height) {
            map.at<uchar>(y, x) = 255;  // 标记为障碍物（白色）
        }
    }
 
    // 5. 保存为 PGM 格式地图（保存到桌面，move_base 可识别）
    cv::imwrite("../scans_r_f.pgm", map);
 
    // 6. 生成配套的 YAML 配置文件（保存到桌面，move_base 必需）
    std::ofstream yaml_file("../scans_r_f.yaml");
    yaml_file << "image: map.pgm\n";          // PGM 地图文件名（相对于YAML文件的路径，这里都在桌面，可直接写文件名）
    yaml_file << "resolution: " << resolution << "\n";  // 分辨率（米/像素）
    yaml_file << "origin: [" << min_x << ", " << min_y << ", 0.0]\n";  // 地图原点（左下角坐标）
    yaml_file << "negate: 0\n";               // 0=白色表示障碍物，1=相反
    yaml_file << "occupied_thresh: 0.65\n";   // 占据阈值
    yaml_file << "free_thresh: 0.196\n";      // 空闲阈值
    yaml_file.close();
 
    std::cout << "地图生成完成！已在桌面保存 map.pgm 和 map.yaml" << std::endl;
    return 0;
}

