
#include <pcl/io/pcd_io.h>
#include <pcl/filters/passthrough.h>
#include <iostream>
 
int main(int argc, char**argv) {
    // 加载点云文件，这里假设要处理的点云文件是 scans3.pcd，若实际文件名不同需修改
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>("../scans.pcd", *cloud) == -1) {
        std::cerr << "错误：无法加载 pcd 文件！请检查文件是否存在或路径是否正确" << std::endl;
        return -1;
    }
    std::cout << "原始点云包含 " << cloud->points.size() << " 个点" << std::endl;
 
    // 创建直通滤波器，用于过滤 Z 轴（高度）方向的点
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("z");  // 指定过滤的字段为 Z 轴（高度）
    // 设置 Z 轴的过滤范围，这里保留 Z 轴在 0.0 到 1.8 之间的点，可根据实际场景调整范围
    pass.setFilterLimits(-0.5, 0.7);
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pass.filter(*filtered_cloud);
 
    // 保存过滤后的点云文件，保存到桌面，文件名为 filtered_scans3.pcd
    pcl::io::savePCDFileASCII("../scans_r.pcd", *filtered_cloud);
    std::cout << "过滤后点云包含 " << filtered_cloud->points.size() << " 个点" << std::endl;
    std::cout << "已将过滤后的点云保存为 scans_r.pcd" << std::endl;
 
    return 0;
}
