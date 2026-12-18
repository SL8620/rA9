cmake_minimum_required(VERSION 3.14)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
project(ankle_mapping)

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(ankle_mapping src/AnkleMapping.cpp)
target_include_directories(ankle_mapping PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(ankle_mapping Eigen3::Eigen)

# P1 校验程序（独立可执行，不接 ROS）：
#   ./test_ankle_mapping [pose_samples.csv] [out_dir]
add_executable(test_ankle_mapping test/test_ankle_mapping.cpp)
target_link_libraries(test_ankle_mapping ankle_mapping)

install(TARGETS ankle_mapping test_ankle_mapping
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(ankle_mapping)
ament_export_dependencies(Eigen3)

ament_package()
