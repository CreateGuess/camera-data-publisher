cmake_minimum_required(VERSION 3.16)
project(camera_data_publisher LANGUAGES CXX)
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "Requires Linux RK3588 with V4L2, MPP, RGA and xbus")
endif()
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(Threads REQUIRED)
find_package(xbus-dev 2.0 CONFIG REQUIRED COMPONENTS client)
find_package(MPP REQUIRED)
find_package(RGA REQUIRED)
find_path(TURBOJPEG_INCLUDE_DIR turbojpeg.h REQUIRED)
find_library(TURBOJPEG_LIBRARY turbojpeg REQUIRED)
add_executable(camera_data_publisher
    src/main.cpp src/publisher_config.cpp src/camera_zed_yuyv_server.cpp src/frame/frame_pool.cpp
    src/backend/rk3588/memory/rk_frame_allocator.cpp
    src/backend/rk3588/rga/rga_backend.cpp
    src/backend/rk3588/rga/uvc_rga.cpp
    src/backend/rk3588/rga/rk_frame_normalizer.cpp
    src/backend/rk3588/mpp/mpp_h264_encoder.cpp)
target_compile_features(camera_data_publisher PRIVATE cxx_std_17)
target_include_directories(camera_data_publisher PRIVATE include ${TURBOJPEG_INCLUDE_DIR})
target_link_libraries(camera_data_publisher PRIVATE xbus::client MPP::MPP RGA::RGA Threads::Threads ${TURBOJPEG_LIBRARY})
target_compile_options(camera_data_publisher PRIVATE -Wall -Wextra -Wpedantic)

# 配置放到可执行文件旁，不依赖启动时的工作目录。
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/config")
if(NOT EXISTS "${CMAKE_CURRENT_BINARY_DIR}/config/publisher.conf")
    configure_file(config/publisher.conf config/publisher.conf COPYONLY)
endif()
