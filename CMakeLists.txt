cmake_minimum_required(VERSION 3.16)
project(v4l2_dmabuf_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(v4l2_dmabuf_demo
    main.cpp
    v4l2_camera.cpp
    yolov8_rknn.cpp drone_tracker.cpp osd_drawer.cpp stream_publisher.cpp
)

target_include_directories(v4l2_dmabuf_demo PRIVATE
    /usr/include/rga
    /home/cat/rknn_model_zoo/3rdparty/rknpu2/include
)

target_compile_options(v4l2_dmabuf_demo PRIVATE -O2 -Wall -Wextra)
target_link_libraries(v4l2_dmabuf_demo PRIVATE pthread rga rknnrt)