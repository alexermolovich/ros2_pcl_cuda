cmake_minimum_required(VERSION 3.18)
project(point_cloud_cuda LANGUAGES CXX CUDA)

set(CMAKE_CUDA_ARCHITECTURES 120)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

enable_language(CUDA)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(point_cloud_cuda_msgs REQUIRED)
find_package(CUDAToolkit REQUIRED)

add_executable(point_cloud
    src/point_cloud.cpp
    src/cu/point_could_generation.cu   
)

set_target_properties(point_cloud PROPERTIES
    CUDA_SEPARABLE_COMPILATION ON
)

target_include_directories(point_cloud PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_compile_features(point_cloud PUBLIC cxx_std_17)

target_link_libraries(point_cloud
    CUDA::cudart
)

ament_target_dependencies(point_cloud
    rclcpp
    std_msgs
    cv_bridge
    point_cloud_cuda_msgs
    sensor_msgs
    geometry_msgs
)

install(TARGETS point_cloud
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()