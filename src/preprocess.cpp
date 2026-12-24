#include "preprocess.h"
#include <sensor_msgs/point_cloud2_iterator.hpp>  // <-- 新增：用于安全读取自定义字段

#define RETURN0     0x00
#define RETURN0AND1 0x10

Preprocess::Preprocess()
        : lidar_type(AVIA), blind(0.01), point_filter_num(1), time_unit(NS) {
    inf_bound = 10;
    N_SCANS = 6;
    SCAN_RATE = 10;
    group_size = 8;
    disA = 0.01;
    disA = 0.1; // B?
    p2l_ratio = 225;
    limit_maxmid = 6.25;
    limit_midmin = 6.25;
    limit_maxmin = 3.24;
    jump_up_limit = 170.0;
    jump_down_limit = 8.0;
    cos160 = 160.0;
    edgea = 2;
    edgeb = 0.1;
    smallp_intersect = 172.5;
    smallp_ratio = 1.2;
    given_offset_time = false;

    jump_up_limit = cos(jump_up_limit / 180 * M_PI);
    jump_down_limit = cos(jump_down_limit / 180 * M_PI);
    cos160 = cos(cos160 / 180 * M_PI);
    smallp_intersect = cos(smallp_intersect / 180 * M_PI);
}

Preprocess::~Preprocess() {}

void Preprocess::set(bool feat_en, int lid_type, double bld, int pfilt_num) {
    lidar_type = lid_type;
    blind = bld;
    point_filter_num = pfilt_num;
    RCLCPP_INFO(rclcpp::get_logger("Preprocess"), "Set parameters - lidar_type: %d, blind: %f, point_filter_num: %d", 
                lid_type, bld, pfilt_num);
}

void Preprocess::process(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg, PointCloudXYZI::Ptr &pcl_out) {
    avia_handler(msg);
    *pcl_out = pl_surf;
}

void Preprocess::process(const sensor_msgs::msg::PointCloud2::SharedPtr &msg, PointCloudXYZI::Ptr &pcl_out) {
    switch (time_unit) {
        case SEC:
            time_unit_scale = 1.e3f;
            break;
        case MS:
            time_unit_scale = 1.f;
            break;
        case US:
            time_unit_scale = 1.e-3f;
            break;
        case NS:
            time_unit_scale = 1.e-6f;
            break;
        default:
            time_unit_scale = 1.f;
            break;
    }

    switch (lidar_type) {
        

        case OUST64:
            oust64_handler(msg);
            break;

        case VELO16:
            velodyne_handler(msg);
            break;

        case HESAIxt32:
            hesai_handler(msg);
            break;

        case UNILIDAR:
            unilidar_handler(msg);
            break;

        case ROBOSENSE:
            robosense_handler(msg);
            break;
        

        // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
        // 新增：LIVOX 支持（用于 Livox Mid-360 发布的 PointCloud2）
        case LIVOX:
            livox_handler(msg);
            break;
        // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<


        // case LIVOX:
        //    RCLCPP_DEBUG(rclcpp::get_logger("Preprocess"), "Processing LIVOX point cloud");
        //    livox_handler(msg);
        //    break;

        default:
            printf("Error LiDAR Type");
            break;
    }
    *pcl_out = pl_surf;
}

void Preprocess::avia_handler(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();
    double t1 = omp_get_wtime();
    int plsize = msg->point_num;

    pl_corn.reserve(plsize);
    pl_surf.reserve(plsize);
    pl_full.resize(plsize);

    uint valid_num = 0;

    for (uint i = 1; i < plsize; i++) {
        if ((msg->points[i].line < N_SCANS) &&
            ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00)) {
            valid_num++;
            if (valid_num % point_filter_num == 0) {
                pl_full[i].x = msg->points[i].x;
                pl_full[i].y = msg->points[i].y;
                pl_full[i].z = msg->points[i].z;
                pl_full[i].intensity = msg->points[i].reflectivity;
                pl_full[i].curvature = msg->points[i].offset_time /
                                       float(1000000); // use curvature as time of each laser points, curvature unit: ms

                if (i == 0) pl_full[i].curvature = fabs(pl_full[i].curvature) < 1.0 ? pl_full[i].curvature : 0.0;
                else pl_full[i].curvature =
                             fabs(pl_full[i].curvature - pl_full[i - 1].curvature) < 1.0 ? pl_full[i].curvature :
                             pl_full[i - 1].curvature + 0.004166667f;

                if ((abs(pl_full[i].x - pl_full[i - 1].x) > 1e-7)
                    || (abs(pl_full[i].y - pl_full[i - 1].y) > 1e-7)
                    || (abs(pl_full[i].z - pl_full[i - 1].z) > 1e-7)
                       && (pl_full[i].x * pl_full[i].x + pl_full[i].y * pl_full[i].y + pl_full[i].z * pl_full[i].z >
                           (blind * blind))) {
                    pl_surf.push_back(pl_full[i]);
                }
            }
        }
    }

}

// 新增：Livox PointCloud2 处理函数 (用于 Mid-360)
void Preprocess::livox_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    //RCLCPP_INFO(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Processing PointCloud2 with %zu points", msg->width * msg->height);
    //RCLCPP_INFO(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Processing PointCloud2 with %u points", static_cast<unsigned int>(msg->width * msg->height));

    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    // 检查字段是否存在 (使用你之前确认的字段名)
    std::string x_field_name = "x";
    std::string y_field_name = "y";
    std::string z_field_name = "z";
    std::string intensity_field_name = "intensity";
    std::string timestamp_field_name = "timestamp";

    const sensor_msgs::msg::PointField* x_field = nullptr;
    const sensor_msgs::msg::PointField* y_field = nullptr;
    const sensor_msgs::msg::PointField* z_field = nullptr;
    const sensor_msgs::msg::PointField* intensity_field = nullptr;
    const sensor_msgs::msg::PointField* timestamp_field = nullptr;

    for (const auto& field : msg->fields) {
        if (field.name == x_field_name) x_field = &field;
        else if (field.name == y_field_name) y_field = &field;
        else if (field.name == z_field_name) z_field = &field;
        else if (field.name == intensity_field_name) intensity_field = &field;
        else if (field.name == timestamp_field_name) timestamp_field = &field;
    }

    // 安全检查：确认所有需要的字段都存在
    if (!x_field || !y_field || !z_field || !intensity_field || !timestamp_field) {
        RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Could not find required fields: x, y, z, intensity, timestamp");
        for (const auto &field : msg->fields) {
            RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "  - %s (offset: %d, datatype: %d)", field.name.c_str(), field.offset, field.datatype);
        }
        return; // 导致 pl_surf 为空，后续会失败
    }

    // 验证字段数据类型是否符合预期 (float32 for x,y,z,intensity; float64 for timestamp)
    // datatype: 7 = float32, 8 = float64 (参考 sensor_msgs/PointField.msg)
    if (x_field->datatype != 7 || y_field->datatype != 7 || z_field->datatype != 7 || 
        intensity_field->datatype != 7 || timestamp_field->datatype != 8) {
        RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), 
                     "[LIVOX HANDLER] Unexpected field datatypes. Expected x,y,z,intensity=7 (float32), timestamp=8 (float64). Got x=%d, y=%d, z=%d, intensity=%d, timestamp=%d",
                     x_field->datatype, y_field->datatype, z_field->datatype, intensity_field->datatype, timestamp_field->datatype);
        return;
    }

    // 验证字段偏移量是否合理 (不会导致单个点内越界)
    // 假设 x,y,z,intensity 是 float32 (4 bytes), timestamp 是 float64 (8 bytes)
    size_t expected_min_point_size = 4 * 4 + 8; // 4 floats + 1 double
    if (msg->point_step < expected_min_point_size) {
        //RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Point step (%zu) is smaller than expected minimum (%zu)", msg->point_step, expected_min_point_size);
        RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Point step (%u) is smaller than expected minimum (%zu)", 
             static_cast<unsigned int>(msg->point_step), expected_min_point_size);
        
        return;
    }

    // 验证 msg->data 大小是否与预期相符
    size_t expected_data_size = (msg->width * msg->height) * msg->point_step;
    if (msg->data.size() != expected_data_size) {
        //RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Data size mismatch. Expected %zu, got %zu", expected_data_size, msg->data.size());
        RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Data size mismatch. Expected %zu, got %zu", expected_data_size, static_cast<size_t>(msg->data.size()));

        // 尝试继续，但要格外小心
    }

    // 数据指针和点数
    const uint8_t* ptr = msg->data.data();
    size_t num_points = msg->width * msg->height;
    size_t point_step = msg->point_step;

    int valid_points_count = 0;

    for (size_t i = 0; i < num_points; ++i) {
        size_t point_start_offset = i * point_step;

        // 安全检查：确保 point_start_offset + point_step 不会超出 msg->data 范围
        if (point_start_offset > msg->data.size() || (point_start_offset + point_step) > msg->data.size()) {
            RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Buffer overrun detected at point %zu. Stopping processing.", i);
            break; // 停止处理，避免段错误
        }

        const uint8_t* point_start = ptr + point_start_offset;

        // 安全检查：确保字段偏移量不会导致单个点内越界
        if (x_field->offset + sizeof(float) > point_step ||
            y_field->offset + sizeof(float) > point_step ||
            z_field->offset + sizeof(float) > point_step ||
            intensity_field->offset + sizeof(float) > point_step ||
            timestamp_field->offset + sizeof(double) > point_step) {
            RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Field offset exceeds point step at point %zu. Stopping processing.", i);
            break; // 停止处理
        }

        // 提取 x, y, z, intensity (float32)
        float x = *reinterpret_cast<const float*>(point_start + x_field->offset);
        float y = *reinterpret_cast<const float*>(point_start + y_field->offset);
        float z = *reinterpret_cast<const float*>(point_start + z_field->offset);
        float intensity = *reinterpret_cast<const float*>(point_start + intensity_field->offset);

        // 提取 timestamp (float64)
        double timestamp = *reinterpret_cast<const double*>(point_start + timestamp_field->offset);

        // 检查坐标是否为 NaN (通常 NaN 会很大)
        if (std::isnan(x) || std::isnan(y) || std::isnan(z)) {
            continue; // 跳过无效点
        }

        PointType point;
        point.x = x;
        point.y = y;
        point.z = z;
        point.intensity = intensity;

        // **关键**：确认 timestamp 的单位！
        // 根据 Livox ROS2 驱动文档和常见配置，PointCloud2 模式下的 timestamp 字段
        // 通常是相对于帧开始的**微秒数 (microseconds)**。
        // Point-LIO 期望 curvature 是相对于帧开始的**秒数 (seconds)**。
        point.curvature = timestamp / 1e6; // 将微秒转换为秒

        // 距离过滤
        double range_sq = point.x * point.x + point.y * point.y + point.z * point.z;
        if (range_sq > blind * blind) {
            pl_surf.push_back(point);
            valid_points_count++;
        }
    }

    //RCLCPP_INFO(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Processed %d valid points out of %zu total points.", valid_points_count, num_points);
    //RCLCPP_INFO(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] Processed %d valid points out of %zu total points.", valid_points_count, static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height));


    if (valid_points_count == 0) {
        RCLCPP_WARN(rclcpp::get_logger("Preprocess"), "[LIVOX HANDLER] No valid points after processing!");
    }
}
// <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<


// 添加robsense雷达实现函数/////////////////////////////////////////////////////////////
void Preprocess::robosense_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    pcl::PointCloud<robosense_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    if (plsize == 0) return;
    pl_surf.reserve(plsize);

    // 检查是否有点时间戳
    bool has_timestamp = false;
    if (pl_orig.points.size() > 0 && pl_orig.points[0].timestamp > 0) {
        has_timestamp = true;
    }

    double time_head = 0.0;
    if (has_timestamp) {
        time_head = pl_orig.points[0].timestamp;
    }

    for (int i = 0; i < plsize; i++) {
        PointType added_pt;
        
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        
        if (has_timestamp) {
            // 使用timestamp字段，转换为相对于第一个点的时间（毫秒）
            added_pt.curvature = (pl_orig.points[i].timestamp - time_head) * 1000.0 * time_unit_scale;
        } else {
            // 如果没有时间戳，设置为0
            added_pt.curvature = 0.0;
        }

        if (i % point_filter_num == 0) {
            if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind)) {
                pl_surf.points.push_back(added_pt);
            }
        }
    }
}
///////////////////////////////////////////////////////////////////////////////////////////

void Preprocess::oust64_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.size();
    pl_corn.reserve(plsize);
    pl_surf.reserve(plsize);


    double time_stamp = rclcpp::Time(msg->header.stamp).seconds();
    // cout << "===================================" << endl;
    // printf("Pt size = %d, N_SCANS = %d\r\n", plsize, N_SCANS);
    for (int i = 0; i < pl_orig.points.size(); i++) {
        if (i % point_filter_num != 0) continue;

        double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                       pl_orig.points[i].z * pl_orig.points[i].z;

        if (range < (blind * blind)) continue;

        Eigen::Vector3d pt_vec;
        PointType added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.curvature = pl_orig.points[i].t * time_unit_scale; // curvature unit: ms

        pl_surf.points.push_back(added_pt);
    }

    // pub_func(pl_surf, pub_full, msg->header.stamp);
    // pub_func(pl_surf, pub_corn, msg->header.stamp);
}

void Preprocess::velodyne_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    if (plsize == 0) return;
    pl_surf.reserve(plsize);

    /*** These variables only works when no point timestamps given ***/
    double omega_l = 0.361 * SCAN_RATE;       // scan angular velocity
    std::vector<bool> is_first(N_SCANS, true);
    std::vector<double> yaw_fp(N_SCANS, 0.0);      // yaw of first scan point
    std::vector<float> yaw_last(N_SCANS, 0.0);   // yaw of last scan point
    std::vector<float> time_last(N_SCANS, 0.0);  // last offset time
    /*****************************************************************/

    if (pl_orig.points[plsize - 1].time > 0) {
        given_offset_time = true;
    } else {
        given_offset_time = false;
        double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
        double yaw_end = yaw_first;
        int layer_first = pl_orig.points[0].ring;
        for (uint i = plsize - 1; i > 0; i--) {
            if (pl_orig.points[i].ring == layer_first) {
                yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
                break;
            }
        }
    }

    for (int i = 0; i < plsize; i++) {
        PointType added_pt;
        // cout<<"!!!!!!"<<i<<" "<<plsize<<endl;

        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;

        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = pl_orig.points[i].time * time_unit_scale;  // curvature unit: ms // cout<<added_pt.curvature<<endl;
        if (!given_offset_time) {
            int layer = pl_orig.points[i].ring;
            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

            if (is_first[layer]) {
                // printf("layer: %d; is first: %d", layer, is_first[layer]);
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.curvature = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.curvature;
                continue;
            }

            // compute offset time
            if (yaw_angle <= yaw_fp[layer]) {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
            } else {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
        }

        if (i % point_filter_num == 0) {
            if (added_pt.x * added_pt.x
                + added_pt.y * added_pt.y
                + added_pt.z * added_pt.z > (blind * blind))
            {
                pl_surf.points.push_back(added_pt);
            }
        }
    }

}

void Preprocess::unilidar_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg)
{
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    pcl::PointCloud<unilidar_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    if (plsize == 0) return;

    pl_surf.reserve(plsize);

    // std::cout << "plsize = " << plsize << ", given_offset_time = " << given_offset_time << std::endl;
    int countElimnated = 0;
    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;
      
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;

      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      
      added_pt.intensity = pl_orig.points[i].intensity;

      added_pt.curvature = pl_orig.points[i].time * time_unit_scale; 

      if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind))
      {
        pl_surf.points.push_back(added_pt);
      }
      else
      {
        countElimnated++;
      }
    }

    // std::cout << "pl_surf.size() = " << pl_surf.size() << ", countElimnated = " << countElimnated << std::endl;
    
}

void Preprocess::hesai_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    pcl::PointCloud<hesai_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    if (plsize == 0) return;
    pl_surf.reserve(plsize);

    /*** These variables only works when no point timestamps given ***/
    double omega_l = 0.361 * SCAN_RATE;       // scan angular velocity
    std::vector<bool> is_first(N_SCANS, true);
    std::vector<double> yaw_fp(N_SCANS, 0.0);      // yaw of first scan point
    std::vector<float> yaw_last(N_SCANS, 0.0);   // yaw of last scan point
    std::vector<float> time_last(N_SCANS, 0.0);  // last offset time
    /*****************************************************************/

    if (pl_orig.points[plsize - 1].timestamp > 0) {
        given_offset_time = true;
    } else {
        given_offset_time = false;
        double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
        double yaw_end = yaw_first;
        int layer_first = pl_orig.points[0].ring;
        for (uint i = plsize - 1; i > 0; i--) {
            if (pl_orig.points[i].ring == layer_first) {
                yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
                break;
            }
        }
    }

    double time_head = pl_orig.points[0].timestamp;

    for (int i = 0; i < plsize; i++) {
        PointType added_pt;
        // cout<<"!!!!!!"<<i<<" "<<plsize<<endl;

        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = (pl_orig.points[i].timestamp - time_head) *
                             1000.f; // time_unit_scale;  // curvature unit: ms // cout<<added_pt.curvature<<endl;
        if (!given_offset_time) {
            int layer = pl_orig.points[i].ring;
            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

            if (is_first[layer]) {
                // printf("layer: %d; is first: %d", layer, is_first[layer]);
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.curvature = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.curvature;
                continue;
            }

            // compute offset time
            if (yaw_angle <= yaw_fp[layer]) {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
            } else {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
        }

        if (i % point_filter_num == 0) {
            if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind)) {
                pl_surf.points.push_back(added_pt);
            }
        }
    }

}

void Preprocess::give_feature(pcl::PointCloud<PointType> &pl, vector<orgtype> &types) {
    int plsize = pl.size();
    int plsize2;
    if (plsize == 0) {
        printf("something wrong\n");
        return;
    }
    uint head = 0;

    while (types[head].range < blind) {
        head++;
    }

    // Surf
    plsize2 = (plsize > group_size) ? (plsize - group_size) : 0;

    Eigen::Vector3d curr_direct(Eigen::Vector3d::Zero());
    Eigen::Vector3d last_direct(Eigen::Vector3d::Zero());

    uint i_nex = 0, i2;
    uint last_i = 0;
    uint last_i_nex = 0;
    int last_state = 0;
    int plane_type;

    for (uint i = head; i < plsize2; i++) {
        if (types[i].range < blind) {
            continue;
        }

        i2 = i;

        plane_type = plane_judge(pl, types, i, i_nex, curr_direct);

        if (plane_type == 1) {
            for (uint j = i; j <= i_nex; j++) {
                if (j != i && j != i_nex) {
                    types[j].ftype = Real_Plane;
                } else {
                    types[j].ftype = Poss_Plane;
                }
            }

            // if(last_state==1 && fabs(last_direct.sum())>0.5)
            if (last_state == 1 && last_direct.norm() > 0.1) {
                double mod = last_direct.transpose() * curr_direct;
                if (mod > -0.707 && mod < 0.707) {
                    types[i].ftype = Edge_Plane;
                } else {
                    types[i].ftype = Real_Plane;
                }
            }

            i = i_nex - 1;
            last_state = 1;
        } else // if(plane_type == 2)
        {
            i = i_nex;
            last_state = 0;
        }

        last_i = i2;
        last_i_nex = i_nex;
        last_direct = curr_direct;
    }

    plsize2 = plsize > 3 ? plsize - 3 : 0;
    for (uint i = head + 3; i < plsize2; i++) {
        if (types[i].range < blind || types[i].ftype >= Real_Plane) {
            continue;
        }

        if (types[i - 1].dista < 1e-16 || types[i].dista < 1e-16) {
            continue;
        }

        Eigen::Vector3d vec_a(pl[i].x, pl[i].y, pl[i].z);
        Eigen::Vector3d vecs[2];

        for (int j = 0; j < 2; j++) {
            int m = -1;
            if (j == 1) {
                m = 1;
            }

            if (types[i + m].range < blind) {
                if (types[i].range > inf_bound) {
                    types[i].edj[j] = Nr_inf;
                } else {
                    types[i].edj[j] = Nr_blind;
                }
                continue;
            }

            vecs[j] = Eigen::Vector3d(pl[i + m].x, pl[i + m].y, pl[i + m].z);
            vecs[j] = vecs[j] - vec_a;

            types[i].angle[j] = vec_a.dot(vecs[j]) / vec_a.norm() / vecs[j].norm();
            if (types[i].angle[j] < jump_up_limit) {
                types[i].edj[j] = Nr_180;
            } else if (types[i].angle[j] > jump_down_limit) {
                types[i].edj[j] = Nr_zero;
            }
        }

        types[i].intersect = vecs[Prev].dot(vecs[Next]) / vecs[Prev].norm() / vecs[Next].norm();
        if (types[i].edj[Prev] == Nr_nor && types[i].edj[Next] == Nr_zero && types[i].dista > 0.0225 &&
            types[i].dista > 4 * types[i - 1].dista) {
            if (types[i].intersect > cos160) {
                if (edge_jump_judge(pl, types, i, Prev)) {
                    types[i].ftype = Edge_Jump;
                }
            }
        } else if (types[i].edj[Prev] == Nr_zero && types[i].edj[Next] == Nr_nor && types[i - 1].dista > 0.0225 &&
                   types[i - 1].dista > 4 * types[i].dista) {
            if (types[i].intersect > cos160) {
                if (edge_jump_judge(pl, types, i, Next)) {
                    types[i].ftype = Edge_Jump;
                }
            }
        } else if (types[i].edj[Prev] == Nr_nor && types[i].edj[Next] == Nr_inf) {
            if (edge_jump_judge(pl, types, i, Prev)) {
                types[i].ftype = Edge_Jump;
            }
        } else if (types[i].edj[Prev] == Nr_inf && types[i].edj[Next] == Nr_nor) {
            if (edge_jump_judge(pl, types, i, Next)) {
                types[i].ftype = Edge_Jump;
            }

        } else if (types[i].edj[Prev] > Nr_nor && types[i].edj[Next] > Nr_nor) {
            if (types[i].ftype == Nor) {
                types[i].ftype = Wire;
            }
        }
    }

    plsize2 = plsize - 1;
    double ratio;
    for (uint i = head + 1; i < plsize2; i++) {
        if (types[i].range < blind || types[i - 1].range < blind || types[i + 1].range < blind) {
            continue;
        }

        if (types[i - 1].dista < 1e-8 || types[i].dista < 1e-8) {
            continue;
        }

        if (types[i].ftype == Nor) {
            if (types[i - 1].dista > types[i].dista) {
                ratio = types[i - 1].dista / types[i].dista;
            } else {
                ratio = types[i].dista / types[i - 1].dista;
            }

            if (types[i].intersect < smallp_intersect && ratio < smallp_ratio) {
                if (types[i - 1].ftype == Nor) {
                    types[i - 1].ftype = Real_Plane;
                }
                if (types[i + 1].ftype == Nor) {
                    types[i + 1].ftype = Real_Plane;
                }
                types[i].ftype = Real_Plane;
            }
        }
    }

    int last_surface = -1;
    for (uint j = head; j < plsize; j++) {
        if (types[j].ftype == Poss_Plane || types[j].ftype == Real_Plane) {
            if (last_surface == -1) {
                last_surface = j;
            }

            if (j == uint(last_surface + point_filter_num - 1)) {
                PointType ap;
                ap.x = pl[j].x;
                ap.y = pl[j].y;
                ap.z = pl[j].z;
                ap.intensity = pl[j].intensity;
                ap.curvature = pl[j].curvature;
                pl_surf.push_back(ap);

                last_surface = -1;
            }
        } else {
            if (types[j].ftype == Edge_Jump || types[j].ftype == Edge_Plane) {
                pl_corn.push_back(pl[j]);
            }
            if (last_surface != -1) {
                PointType ap;
                for (uint k = last_surface; k < j; k++) {
                    ap.x += pl[k].x;
                    ap.y += pl[k].y;
                    ap.z += pl[k].z;
                    ap.intensity += pl[k].intensity;
                    ap.curvature += pl[k].curvature;
                }
                ap.x /= (j - last_surface);
                ap.y /= (j - last_surface);
                ap.z /= (j - last_surface);
                ap.intensity /= (j - last_surface);
                ap.curvature /= (j - last_surface);
                pl_surf.push_back(ap);
            }
            last_surface = -1;
        }
    }
}

void Preprocess::pub_func(PointCloudXYZI &pl, const rclcpp::Time &ct) {
    pl.height = 1;
    pl.width = pl.size();
    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(pl, output);
    output.header.frame_id = "livox";
    output.header.stamp = ct;
}

int Preprocess::plane_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i_cur, uint &i_nex,
                            Eigen::Vector3d &curr_direct) {
    double group_dis = disA * types[i_cur].range + disB;
    group_dis = group_dis * group_dis;
    // i_nex = i_cur;

    double two_dis;
    vector<double> disarr;
    disarr.reserve(20);

    for (i_nex = i_cur; i_nex < i_cur + group_size; i_nex++) {
        if (types[i_nex].range < blind) {
            curr_direct.setZero();
            return 2;
        }
        disarr.push_back(types[i_nex].dista);
    }

    for (;;) {
        if ((i_cur >= pl.size()) || (i_nex >= pl.size())) break;

        if (types[i_nex].range < blind) {
            curr_direct.setZero();
            return 2;
        }
        vx = pl[i_nex].x - pl[i_cur].x;
        vy = pl[i_nex].y - pl[i_cur].y;
        vz = pl[i_nex].z - pl[i_cur].z;
        two_dis = vx * vx + vy * vy + vz * vz;
        if (two_dis >= group_dis) {
            break;
        }
        disarr.push_back(types[i_nex].dista);
        i_nex++;
    }

    double leng_wid = 0;
    double v1[3], v2[3];
    for (uint j = i_cur + 1; j < i_nex; j++) {
        if ((j >= pl.size()) || (i_cur >= pl.size())) break;
        v1[0] = pl[j].x - pl[i_cur].x;
        v1[1] = pl[j].y - pl[i_cur].y;
        v1[2] = pl[j].z - pl[i_cur].z;

        v2[0] = v1[1] * vz - vy * v1[2];
        v2[1] = v1[2] * vx - v1[0] * vz;
        v2[2] = v1[0] * vy - vx * v1[1];

        double lw = v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2];
        if (lw > leng_wid) {
            leng_wid = lw;
        }
    }


    if ((two_dis * two_dis / leng_wid) < p2l_ratio) {
        curr_direct.setZero();
        return 0;
    }

    uint disarrsize = disarr.size();
    for (uint j = 0; j < disarrsize - 1; j++) {
        for (uint k = j + 1; k < disarrsize; k++) {
            if (disarr[j] < disarr[k]) {
                leng_wid = disarr[j];
                disarr[j] = disarr[k];
                disarr[k] = leng_wid;
            }
        }
    }

    if (disarr[disarr.size() - 2] < 1e-16) {
        curr_direct.setZero();
        return 0;
    }

    if (lidar_type == AVIA) {
        double dismax_mid = disarr[0] / disarr[disarrsize / 2];
        double dismid_min = disarr[disarrsize / 2] / disarr[disarrsize - 2];

        if (dismax_mid >= limit_maxmid || dismid_min >= limit_midmin) {
            curr_direct.setZero();
            return 0;
        }
    } else {
        double dismax_min = disarr[0] / disarr[disarrsize - 2];
        if (dismax_min >= limit_maxmin) {
            curr_direct.setZero();
            return 0;
        }
    }

    curr_direct << vx, vy, vz;
    curr_direct.normalize();
    return 1;
}

bool Preprocess::edge_jump_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i, Surround nor_dir) {
    if (nor_dir == 0) {
        if (types[i - 1].range < blind || types[i - 2].range < blind) {
            return false;
        }
    } else if (nor_dir == 1) {
        if (types[i + 1].range < blind || types[i + 2].range < blind) {
            return false;
        }
    }
    double d1 = types[i + nor_dir - 1].dista;
    double d2 = types[i + 3 * nor_dir - 2].dista;
    double d;

    if (d1 < d2) {
        d = d1;
        d1 = d2;
        d2 = d;
    }

    d1 = sqrt(d1);
    d2 = sqrt(d2);

    if (d1 > edgea * d2 || (d1 - d2) > edgeb) {
        return false;
    }

    return true;
}
