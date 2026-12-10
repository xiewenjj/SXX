cmake_minimum_required(VERSION 3.24)
project(GuavaDefectInspectorCpp VERSION 0.2.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 6.5 REQUIRED COMPONENTS Widgets)
find_package(OpenCV 4.8 REQUIRED COMPONENTS core imgproc imgcodecs dnn photo)
option(GUAVA_ENABLE_CUDA "Enable ONNX Runtime CUDA Execution Provider" OFF)

set(ONNXRUNTIME_ROOT "" CACHE PATH "ONNX Runtime SDK root")
if(NOT ONNXRUNTIME_ROOT AND DEFINED ENV{ONNXRUNTIME_ROOT})
    set(ONNXRUNTIME_ROOT "$ENV{ONNXRUNTIME_ROOT}")
endif()
if(NOT EXISTS "${ONNXRUNTIME_ROOT}/include/onnxruntime_cxx_api.h")
    message(FATAL_ERROR "Set ONNXRUNTIME_ROOT to the extracted ONNX Runtime SDK directory.")
endif()
find_library(ONNXRUNTIME_LIBRARY NAMES onnxruntime
    PATHS "${ONNXRUNTIME_ROOT}/lib" "${ONNXRUNTIME_ROOT}/lib64" REQUIRED)

add_executable(GuavaDefectInspectorCpp WIN32
    src/main.cpp src/onnx_session.cpp src/onnx_session.h)
target_include_directories(GuavaDefectInspectorCpp PRIVATE
    "${ONNXRUNTIME_ROOT}/include" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(GuavaDefectInspectorCpp PRIVATE
    Qt6::Widgets ${OpenCV_LIBS} "${ONNXRUNTIME_LIBRARY}")

if(GUAVA_ENABLE_CUDA)
    target_compile_definitions(GuavaDefectInspectorCpp PRIVATE GUAVA_ENABLE_CUDA=1)
    message(STATUS "CUDA EP enabled; deploy matching CUDA/cuDNN runtime libraries.")
else()
    message(STATUS "CPU ONNX Runtime build; CPU inference remains available.")
endif()

if(WIN32)
    add_custom_command(TARGET GuavaDefectInspectorCpp POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${ONNXRUNTIME_ROOT}/lib/onnxruntime.dll"
            "$<TARGET_FILE_DIR:GuavaDefectInspectorCpp>" VERBATIM)
endif()
