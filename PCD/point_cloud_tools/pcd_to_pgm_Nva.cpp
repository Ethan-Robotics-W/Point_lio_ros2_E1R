#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <opencv2/opencv.hpp>
#include <vector>
#include <fstream>
#include <float.h>

int main() {
    // 1. 加载点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>("../0_0_0.pcd", *cloud) == -1) {
        std::cerr << "错误：无法加载 static_cloud.pcd 文件！" << std::endl;
        return -1;
    }

    // 2. 获取点云范围
    float min_x = FLT_MAX, max_x = -FLT_MAX;
    float min_y = FLT_MAX, max_y = -FLT_MAX;

    for (const auto& p : cloud->points) {
        min_x = std::min(min_x, p.x);
        max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y);
        max_y = std::max(max_y, p.y);
    }

    // 3. 分辨率（米/像素）
    float resolution = 0.05;  // 地图越精细越小

    int width = static_cast<int>((max_x - min_x) / resolution) + 1;
    int height = static_cast<int>((max_y - min_y) / resolution) + 1;

    std::cout << "生成地图尺寸： " << width << " x " << height << std::endl;

    // 4. 创建地图（黑色=空闲，白色=障碍）
    cv::Mat map = cv::Mat::zeros(height, width, CV_8UC1);

    for (const auto& p : cloud->points) {
        int x = static_cast<int>((p.x - min_x) / resolution);
        int y = static_cast<int>((p.y - min_y) / resolution);

        // **Y flip**：OpenCV (0,0)=左上；ROS 地图 origin 在左下
        int y_flip = height - 1 - y;

        if (x >= 0 && x < width && y_flip >= 0 && y_flip < height) {
            map.at<uchar>(y_flip, x) = 255;  
        }
    }

    // 5. 保存 PGM（ROS Nav2、map_server 可直接用）
    cv::imwrite("../map.pgm", map);

    // 6. 保存 YAML
    std::ofstream yaml("../map.yaml");
    yaml << "image: map.pgm\n";
    yaml << "resolution: " << resolution << "\n";
    yaml << "origin: [" << min_x << ", " << min_y << ", 0.0]\n";  // 左下角
    yaml << "negate: 0\n";
    yaml << "occupied_thresh: 0.65\n";
    yaml << "free_thresh: 0.196\n";
    yaml.close();

    std::cout << "地图生成完成：map.pgm + map.yaml 已保存到 /home/vd/Desktop/" << std::endl;
    return 0;
}
