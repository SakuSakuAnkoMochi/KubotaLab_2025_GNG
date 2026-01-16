cmake_minimum_required(VERSION 3.11)
#cmake_policy(SET CMP0144 NEW)       # ←これを追加
project(GNG)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# C++の標準規格を20に設定
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
# PCL本体の検索 (必要なコンポーネントを指定)
find_package(PCL REQUIRED COMPONENTS common filters)

# ROSのPCL変換用パッケージの検索
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)

add_executable(Ros2GNG src/main3.cpp)
# 3. インクルードパスとリンクの設定
target_include_directories(Ros2GNG PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(Ros2GNG 
  rclcpp 
  sensor_msgs 
  visualization_msgs 
  pcl_conversions 
)
# PCLライブラリのリンク
target_link_libraries(Ros2GNG ${PCL_LIBRARIES})

install(TARGETS
  Ros2GNG
  DESTINATION lib/${PROJECT_NAME}
)


ament_package()
