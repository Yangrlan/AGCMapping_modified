cmake_minimum_required(VERSION 3.0.2)
project(ga_slam)

# C++ Standard
set(CMAKE_CXX_STANDARD 17)
include_directories(${CMAKE_CURRENT_SOURCE_DIR})
add_definitions(-std=c++17 -g)
set(CMAKE_BUILD_TYPE "Release")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  pcl_conversions
  pcl_ros
)

set(Eigen3_DIR "$ENV{HOME}/agcmapping_ws/third_party/eigen-3.4.0/share/eigen3/cmake")
set(GTSAM_DIR "$ENV{HOME}/agcmapping_ws/third_party/gtsam_install/lib/cmake/GTSAM")
find_package(nlohmann_json REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)

set(GTSAM_ROOT "$ENV{HOME}/agcmapping_ws/third_party/gtsam_install")

# 设置头文件目录
set(GTSAM_INCLUDE_DIRS "${GTSAM_ROOT}/include")
# 设置库文件目录
set(GTSAM_LIBRARIES "${GTSAM_ROOT}/lib/libgtsam.so")
include_directories(BEFORE ${EIGEN3_INCLUDE_DIR})
include_directories(${GTSAM_INCLUDE_DIRS})
message(STATUS "Found Eigen3 DIR: ${EIGEN3_INCLUDE_DIR}")
message(STATUS "Found GTSAM DIR: ${GTSAM_INCLUDE_DIRS}")
message(STATUS "Found Eigen3 version: ${Eigen3_VERSION}")
# 包含头文件目录
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/include
  ${CMAKE_PREFIX_PATH}/include
)

# 声明catkin包
catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs pcl_conversions pcl_ros
)

# 编译可执行文件
add_executable(ga_slam src/main.cpp src/pc_proccess.cpp src/match.cpp src/tcf.cpp src/optimizer.cpp)
# 链接库给main_node
target_link_libraries(ga_slam
  ${catkin_LIBRARIES}
  gtsam
  # ${TBB_LIBRARIES}
  OpenMP::OpenMP_CXX  # 添加 OpenMP 库
  "/usr/lib/x86_64-linux-gnu/libtbb.so.2"
)
# 设置 OpenMP 线程数（可选，运行时也可以通过环境变量设置）
set(OPENMP_NUM_THREADS 4)
add_definitions(-DOPENMP_NUM_THREADS=${OPENMP_NUM_THREADS})  

# 安装可执行文件
install(TARGETS ga_slam
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# 安装 Python 脚本
install(PROGRAMS
  scripts/generate_gd_corrs.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(PROGRAMS
  scripts/generate_gd_ransac.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
