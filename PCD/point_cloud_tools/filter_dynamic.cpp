
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <iostream>
 
int main() {
    // 1. 加载原始点云（路径适配新文件夹结构）
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>("../scans_r.pcd", *cloud) == -1) {
        std::cerr << "错误：无法加载 filtered_scans3.pcd 文件！" << std::endl;
        return -1;
    }
    std::cout << "原始点云点数: " << cloud->points.size() << std::endl;
 
    // 2. 统计滤波（去除离群噪声）
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered_sor(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud);
    sor.setMeanK(25);   //50
    sor.setStddevMulThresh(1.5);//1.0
    sor.filter(*cloud_filtered_sor);
    std::cout << "统计滤波后点数: " << cloud_filtered_sor->points.size() << std::endl;
 
    // 3. 半径滤波（去除动态障碍）
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_static(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::RadiusOutlierRemoval<pcl::PointXYZ> ror;
    ror.setInputCloud(cloud_filtered_sor);
    ror.setRadiusSearch(2.5);//0.5
    ror.setMinNeighborsInRadius(3);//10
    ror.filter(*cloud_static);
    std::cout << "去除动态障碍后点数: " << cloud_static->points.size() << std::endl;
 
    // 4. 保存结果（保持保存到桌面）
    pcl::io::savePCDFileASCII("../scans_r_f.pcd", *cloud_static);
    std::cout << "已保存静态点云到 static_cloud.pcd" << std::endl;
 
    return 0;
}
