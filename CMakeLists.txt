cmake_minimum_required(VERSION 3.10)
project(IntegratedNavigation)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 添加Eigen库的包含路径
include_directories(E:/DEMO/c-cpp_projects/eigen-3.4.0)

# 收集所有源文件
set(SOURCE_FILES
    IntegratedNavigation/main.cpp
    IntegratedNavigation/Alignment.cpp
    IntegratedNavigation/Attitude_Update.cpp
    IntegratedNavigation/GNSSData.cpp
    IntegratedNavigation/GNSSUpdate.cpp
    IntegratedNavigation/IMUData.cpp
    IntegratedNavigation/INSUpdate.cpp
    IntegratedNavigation/Initialize.cpp
    IntegratedNavigation/LocationUpdate.cpp
    IntegratedNavigation/SpeedUpdate.cpp
    IntegratedNavigation/data_output.cpp
    IntegratedNavigation/function.cpp
)

# 收集所有头文件
set(HEADER_FILES
    IntegratedNavigation/Alignment.h
    IntegratedNavigation/Attitude_Update.h
    IntegratedNavigation/GNSSData.h
    IntegratedNavigation/GNSSUpdate.h
    IntegratedNavigation/IMUData.h
    IntegratedNavigation/INSUpdate.h
    IntegratedNavigation/Initialize.h
    IntegratedNavigation/LocationUpdate.h
    IntegratedNavigation/SpeedUpdate.h
    IntegratedNavigation/config.h
    IntegratedNavigation/data_output.h
    IntegratedNavigation/function.h
)

# 创建可执行文件
add_executable(IntegratedNavigation ${SOURCE_FILES} ${HEADER_FILES})
