cmake_minimum_required(VERSION 3.8)
#cmake_policy(SET CMP0048 NEW)
project(inno_lidar C CXX)

set(POINT_TYPE XYZI_TIME)

set(CMAKE_BUILD_TYPE Release)
add_definitions(-O3)
if (CMAKE_BUILD_TYPE STREQUAL "")
  set(CMAKE_BUQUIETILD_TYPE Release)
  add_definitions(-O3)
endif()

include_directories(${CMAKE_CURRENT_LIST_DIR}/../)
if(WIN32)
    message(STATUS "Windows")
    set(LIB_DIR ${CMAKE_CURRENT_LIST_DIR}/../lib/win)
elseif(UNIX)
    message(STATUS "Linux/Unix")
    set(LIB_DIR ${CMAKE_CURRENT_LIST_DIR}/../lib/linux)
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(SYS_FRAMEWORK "aarch64")
else()
  set(SYS_FRAMEWORK "x86_64")
endif()

link_directories("${LIB_DIR}/${SYS_FRAMEWORK}")


if(${POINT_TYPE} STREQUAL "XYZI")
  add_definitions(-DPOINT_TYPE_XYZI)
elseif(${POINT_TYPE} STREQUAL "XYZI_TIME")
  add_definitions(-DPOINT_TYPE_TIME)
else()
  add_definitions(-DPOINT_TYPE_SOURCE)
endif()
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(${PROJECT_NAME} main.cpp)


target_compile_options(${PROJECT_NAME} PRIVATE
  -O3
#  -march=native    # 生成当前CPU专属指令集
  -flto            # 链接时优化
)
set_target_properties(${PROJECT_NAME} PROPERTIES
  INTERPROCEDURAL_OPTIMIZATION TRUE  # 启用LTO
)

target_link_libraries(${PROJECT_NAME}
                      ${YAML_CPP_LIBRARIES}
                      ${inno_driver_LIBRARIES}
                      ${EXTERNAL_LIBS}
                      Threads::Threads
                      multi_driver
                      inno_driver)