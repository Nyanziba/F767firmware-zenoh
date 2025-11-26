cmake_minimum_required(VERSION 3.16)
project(zenoh_pc LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Protobuf REQUIRED)

add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../firmware/Lib/zenoh-pico ${CMAKE_BINARY_DIR}/zenoh-pico)

set(PROTO_FILES proto/imu.proto)
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${PROTO_FILES})

add_executable(zenoh_pc
    src/main.cpp
    ${PROTO_SRCS}
    ${PROTO_HDRS}
)

target_include_directories(zenoh_pc PRIVATE
    ${Protobuf_INCLUDE_DIRS}
    ${CMAKE_CURRENT_BINARY_DIR}
    ${CMAKE_CURRENT_BINARY_DIR}/proto
)

target_link_libraries(zenoh_pc PRIVATE
    protobuf::libprotobuf
    zenohpico::lib
)
