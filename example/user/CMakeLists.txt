add_subdirectory(vln-governer)

# 从 Unitree 分支编译录像控制库，仅复用现有 DDS 构建中的第三方依赖。
set(REALSENSE_UNITREE_ROOT "${PROJECT_SOURCE_DIR}/../../librealsense-unitree" CACHE PATH
    "librealsense-unitree source directory")
set(REALSENSE_DDS_DEPS "${REALSENSE_ROOT}/build_dds" CACHE PATH
    "DDS build directory containing Fast DDS, Fast CDR, foonathan_memory and JSON")

# realdds 的 CMake 目标通过 dds 获取 Fast DDS 依赖。
add_library(dds INTERFACE)
target_include_directories(dds SYSTEM INTERFACE
    "${REALSENSE_DDS_DEPS}/third-party/fastdds/include"
    "${REALSENSE_DDS_DEPS}/_deps/fastdds-build/include"
    "${REALSENSE_DDS_DEPS}/third-party/fastdds/thirdparty/fastcdr/include"
    "${REALSENSE_DDS_DEPS}/_deps/fastdds-build/thirdparty/fastcdr/include"
    "${REALSENSE_DDS_DEPS}/third-party/foonathan_memory/include"
    "${REALSENSE_DDS_DEPS}/_deps/foonathan_memory-build/src")
target_link_libraries(dds INTERFACE
    "${REALSENSE_DDS_DEPS}/Release/libfastrtps.a"
    "${REALSENSE_DDS_DEPS}/Release/libfastcdr.a"
    "${REALSENSE_DDS_DEPS}/Release/libfoonathan_memory-0.7.3.a"
    Threads::Threads ${CMAKE_DL_LIBS} rt)

set(REPO_ROOT "${REALSENSE_UNITREE_ROOT}")
set(BUILD_EASYLOGGINGPP ON)
add_subdirectory("${REALSENSE_UNITREE_ROOT}/third-party/rsutils" rsutils EXCLUDE_FROM_ALL)
target_compile_definitions(rsutils PUBLIC BUILD_EASYLOGGINGPP ELPP_THREAD_SAFE)
target_include_directories(rsutils SYSTEM PUBLIC
    "${REALSENSE_UNITREE_ROOT}"
    "${REALSENSE_DDS_DEPS}/third-party/json/include")
add_subdirectory("${REALSENSE_UNITREE_ROOT}/third-party/realdds" realdds EXCLUDE_FROM_ALL)

add_library(realsense_recorder OBJECT realsense_recorder.cpp)
target_link_libraries(realsense_recorder PRIVATE realdds)
using_easyloggingpp(realsense_recorder)

add_executable(rule_app
    rule_app.cpp
    parse.cpp)
target_link_libraries(rule_app PRIVATE unitree_sdk2 realsense_recorder)
