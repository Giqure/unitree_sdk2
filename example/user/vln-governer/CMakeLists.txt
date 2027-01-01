find_package(CURL REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
add_executable(vln_governer
    main.cpp
    realsense_camera.cpp
    simplevln_client.cpp
    observation_history.cpp
    action_parser.cpp
    motion_controller.cpp)

# 使用与 realtime.cpp 相同的 DDS 版 librealsense。
set(REALSENSE_ROOT "${PROJECT_SOURCE_DIR}/../../librealsense-2.58.3" CACHE PATH
    "librealsense source directory containing build_dds")
target_include_directories(vln_governer SYSTEM PRIVATE "${REALSENSE_ROOT}/include" ${CURL_INCLUDE_DIRS})
target_link_libraries(vln_governer PRIVATE
    "${REALSENSE_ROOT}/build_dds/Release/librealsense2.so"
    ${CURL_LIBRARIES}
    nlohmann_json::nlohmann_json
    ${OpenCV_LIBS}
    OpenSSL::Crypto
    Threads::Threads
    unitree_sdk2)
