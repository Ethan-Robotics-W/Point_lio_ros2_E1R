#include <pcl/io/pcd_io.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/point_types.h>
#include <opencv2/opencv.hpp>
#include <vector>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>

// 函数声明
int remove_ceiling(const std::string& input_file, const std::string& output_file, float min_z = -1.5, float max_z = 0.8);
int filter_dynamic(const std::string& input_file, const std::string& output_file);
int pcd_to_pgm(const std::string& input_file, const std::string& pgm_file, const std::string& yaml_file, float resolution = 0.05);
int process_pcd_to_map(const std::string& input_file, const std::string& output_prefix, float min_z = -1.5, float max_z = 0.8, float resolution = 0.05);

/**
 * @brief 移除点云中的天花板和地面以下的点
 * @param input_file 输入PCD文件路径
 * @param output_file 输出PCD文件路径
 * @param min_z Z轴最小值
 * @param max_z Z轴最大值
 * @return 0表示成功，-1表示失败
 */
int remove_ceiling(const std::string& input_file, const std::string& output_file, float min_z, float max_z) {
    // 加载点云文件
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(input_file, *cloud) == -1) {
        std::cerr << "错误：无法加载 pcd 文件: " << input_file << std::endl;
        return -1;
    }
    std::cout << "原始点云包含 " << cloud->points.size() << " 个点" << std::endl;

    // 创建直通滤波器，用于过滤 Z 轴（高度）方向的点
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("z");  // 指定过滤的字段为 Z 轴（高度）
    pass.setFilterLimits(min_z, max_z);  // 设置 Z 轴的过滤范围
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pass.filter(*filtered_cloud);

    // 保存过滤后的点云文件
    pcl::io::savePCDFileASCII(output_file, *filtered_cloud);
    std::cout << "过滤后点云包含 " << filtered_cloud->points.size() << " 个点" << std::endl;
    std::cout << "已将过滤后的点云保存为 " << output_file << std::endl;

    return 0;
}

/**
 * @brief 过滤动态障碍物和噪声点
 * @param input_file 输入PCD文件路径
 * @param output_file 输出PCD文件路径
 * @return 0表示成功，-1表示失败
 */
int filter_dynamic(const std::string& input_file, const std::string& output_file) {
    // 1. 加载原始点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(input_file, *cloud) == -1) {
        std::cerr << "错误：无法加载点云文件: " << input_file << std::endl;
        return -1;
    }
    std::cout << "原始点云点数: " << cloud->points.size() << std::endl;

    // 2. 统计滤波（去除离群噪声）
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered_sor(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud);
    sor.setMeanK(50);
    sor.setStddevMulThresh(1.0);
    sor.filter(*cloud_filtered_sor);
    std::cout << "统计滤波后点数: " << cloud_filtered_sor->points.size() << std::endl;

    // 3. 半径滤波（去除动态障碍）
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_static(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::RadiusOutlierRemoval<pcl::PointXYZ> ror;
    ror.setInputCloud(cloud_filtered_sor);
    ror.setRadiusSearch(0.5);
    ror.setMinNeighborsInRadius(10);
    ror.filter(*cloud_static);
    std::cout << "去除动态障碍后点数: " << cloud_static->points.size() << std::endl;

    // 4. 保存结果
    pcl::io::savePCDFileASCII(output_file, *cloud_static);
    std::cout << "已保存静态点云到 " << output_file << std::endl;

    return 0;
}

/**
 * @brief 将PCD点云转换为PGM格式的占据栅格地图
 * @param input_file 输入PCD文件路径
 * @param pgm_file 输出PGM文件路径
 * @param yaml_file 输出YAML配置文件路径
 * @param resolution 地图分辨率（米/像素）
 * @return 0表示成功，-1表示失败
 */
int pcd_to_pgm(const std::string& input_file, const std::string& pgm_file, const std::string& yaml_file, float resolution) {
    // 1. 加载静态点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(input_file, *cloud) == -1) {
        std::cerr << "错误：无法加载点云文件: " << input_file << std::endl;
        return -1;
    }

    // 2. 确定点云 x/y 坐标范围（用于计算地图尺寸）
    float min_x = std::numeric_limits<float>::max(), max_x = std::numeric_limits<float>::lowest();
    float min_y = std::numeric_limits<float>::max(), max_y = std::numeric_limits<float>::lowest();
    for (const auto& point : cloud->points) {
        min_x = std::min(min_x, point.x);
        max_x = std::max(max_x, point.x);
        min_y = std::min(min_y, point.y);
        max_y = std::max(max_y, point.y);
    }

    // 3. 设置地图分辨率
    int width = static_cast<int>((max_x - min_x) / resolution) + 1;   // 地图宽度（像素）
    int height = static_cast<int>((max_y - min_y) / resolution) + 1;  // 地图高度（像素）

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

    // 5. 保存为 PGM 格式地图
    cv::imwrite(pgm_file, map);

    // 6. 生成配套的 YAML 配置文件
    std::ofstream yaml_file_stream(yaml_file);
    yaml_file_stream << "image: " << pgm_file.substr(pgm_file.find_last_of("/\\") + 1) << "\n";
    yaml_file_stream << "resolution: " << resolution << "\n";
    yaml_file_stream << "origin: [" << min_x << ", " << min_y << ", 0.0]\n";
    yaml_file_stream << "negate: 0\n";
    yaml_file_stream << "occupied_thresh: 0.65\n";
    yaml_file_stream << "free_thresh: 0.196\n";
    yaml_file_stream.close();

    std::cout << "地图生成完成！已保存 " << pgm_file << " 和 " << yaml_file << std::endl;
    return 0;
}

/**
 * @brief 完整处理流程：从原始PCD到2D占据栅格地图
 * @param input_file 输入PCD文件路径
 * @param output_prefix 输出文件前缀
 * @param min_z Z轴过滤最小值
 * @param max_z Z轴过滤最大值
 * @param resolution 地图分辨率
 * @return 0表示成功，-1表示失败
 */
int process_pcd_to_map(const std::string& input_file, const std::string& output_prefix, float min_z, float max_z, float resolution) {
    std::string intermediate_file1 = output_prefix + "_height_filtered.pcd";
    std::string intermediate_file2 = output_prefix + "_static.pcd";
    std::string pgm_file = output_prefix + ".pgm";
    std::string yaml_file = output_prefix + ".yaml";

    std::cout << "=== 开始处理PCD到2D地图 ===" << std::endl;

    // 步骤1: 移除天花板和地面以下的点
    std::cout << "步骤1: 移除天花板和地面以下的点..." << std::endl;
    if (remove_ceiling(input_file, intermediate_file1, min_z, max_z) != 0) {
        std::cerr << "步骤1失败!" << std::endl;
        return -1;
    }

    // 步骤2: 过滤动态障碍物和噪声
    std::cout << "步骤2: 过滤动态障碍物和噪声..." << std::endl;
    if (filter_dynamic(intermediate_file1, intermediate_file2) != 0) {
        std::cerr << "步骤2失败!" << std::endl;
        return -1;
    }

    // 步骤3: 转换为PGM地图
    std::cout << "步骤3: 转换为PGM地图..." << std::endl;
    if (pcd_to_pgm(intermediate_file2, pgm_file, yaml_file, resolution) != 0) {
        std::cerr << "步骤3失败!" << std::endl;
        return -1;
    }

    std::cout << "=== 处理完成 ===" << std::endl;
    std::cout << "中间文件1 (高度过滤): " << intermediate_file1 << std::endl;
    std::cout << "中间文件2 (静态点云): " << intermediate_file2 << std::endl;
    std::cout << "最终地图文件: " << pgm_file << " 和 " << yaml_file << std::endl;

    return 0;
}

// 主函数 - 可以作为独立程序运行
int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "用法: " << argv[0] << " <输入PCD文件> [输出文件前缀]" << std::endl;
        std::cerr << "示例: " << argv[0] << " scans.pcd map" << std::endl;
        return -1;
    }

    std::string input_file = argv[1];
    std::string output_prefix = (argc > 2) ? argv[2] : "output_map";

    return process_pcd_to_map(input_file, output_prefix);
}