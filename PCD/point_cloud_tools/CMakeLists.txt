cmake_minimum_required(VERSION 3.10)
project(point_cloud_tools)

# C++14 或更高（PCL 通常需要 C++14）
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找 PCL
find_package(PCL REQUIRED COMPONENTS common io filters)

# 查找 OpenCV（仅 pcd_to_pgm 需要）
find_package(OpenCV REQUIRED)

# 包含目录
include_directories(${PCL_INCLUDE_DIRS})
include_directories(${OpenCV_INCLUDE_DIRS})

# 编译选项（PCL 通常需要）
add_definitions(${PCL_DEFINITIONS})

# ========== 可执行文件 1: filter_dynamic ==========
add_executable(filter_dynamic filter_dynamic.cpp)
target_link_libraries(filter_dynamic ${PCL_LIBRARIES})

# ========== 可执行文件 2: pcd_to_pgm ==========
add_executable(pcd_to_pgm pcd_to_pgm.cpp)
target_link_libraries(pcd_to_pgm ${PCL_LIBRARIES} ${OpenCV_LIBS})

# ========== 可执行文件 3: remove_ceiling ==========
add_executable(remove_ceiling remove_ceiling.cpp)
target_link_libraries(remove_ceiling ${PCL_LIBRARIES})
