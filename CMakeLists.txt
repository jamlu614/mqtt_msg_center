cmake_minimum_required(VERSION 3.10.0)
project(mqtt_msg_center VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS_DEBUG "-g -O0")

include_directories(proto)
include_directories(${CMAKE_SOURCE_DIR}/metro)
link_directories(${CMAKE_SOURCE_DIR}/metro)
file(GLOB proto_src proto/*cc)

# 查找 Eigen3
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})

add_executable(${PROJECT_NAME} main.cpp ${proto_src})

target_link_libraries(
    ${PROJECT_NAME}
    uuid
    mosquitto
    protobuf
    gac_ipc_metro
    pthread
    rt
    inih
)

