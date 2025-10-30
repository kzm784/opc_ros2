cmake_minimum_required(VERSION 3.8)
project(opc_ros2)

# C++/警告
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 依存
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(Open3D REQUIRED)
find_package(Eigen REQUIRED)         # ${EIGEN3_INCLUDE_DIRS} を使う前提
find_package(OpenMP)                 # 任意（見つかったら使う）

# ===== opc_map_creater (SHARED) =====
add_library(opc_map_creater SHARED
  src/opc_map_creater.cpp
)

# include
target_include_directories(opc_map_creater PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

# PCL 定義（古い環境向け）
if(PCL_DEFINITIONS)
  target_compile_definitions(opc_map_creater PRIVATE ${PCL_DEFINITIONS})
endif()

# ament 依存
ament_target_dependencies(opc_map_creater
  rclcpp
  rclcpp_components
)

# リンク
target_link_libraries(opc_map_creater
  Open3D::Open3D
  ${PCL_LIBRARIES}
)

# OpenMP（見つかった時だけ）
if(OpenMP_CXX_FOUND)
  target_link_libraries(opc_map_creater OpenMP::OpenMP_CXX)
  target_compile_definitions(opc_map_creater PRIVATE USE_OPENMP=1)
endif()

set_target_properties(opc_map_creater PROPERTIES
  POSITION_INDEPENDENT_CODE ON
)

# コンポーネント登録（実行ファイルも生成）
rclcpp_components_register_node(opc_map_creater
  PLUGIN "opc::OpcMapCreater"
  EXECUTABLE opc_map_creater_node
)

# ===== opc_publisher (SHARED) =====
add_library(opc_publisher SHARED
  src/opc_publisher.cpp
)

target_include_directories(opc_publisher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(opc_publisher
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  pcl_conversions
)

target_link_libraries(opc_publisher
  ${PCL_LIBRARIES}
)

set_target_properties(opc_publisher PROPERTIES
  POSITION_INDEPENDENT_CODE ON
)

rclcpp_components_register_node(opc_publisher
  PLUGIN "opc::OpcPublisher"
  EXECUTABLE opc_publisher_node
)

# ===== install =====
install(
  TARGETS opc_map_creater opc_map_creater_node
         opc_publisher   opc_publisher_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
