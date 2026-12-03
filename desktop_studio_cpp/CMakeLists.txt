cmake_minimum_required(VERSION 3.20)
project(NexusArmStudio VERSION 4.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(NexusArmStudio WIN32
    src/main.cpp
    src/kinematics.hpp
    src/kinematics.cpp
    src/transport.hpp
    src/transport.cpp
    src/studio_app.hpp
    src/studio_app.cpp
)

target_include_directories(NexusArmStudio PRIVATE src)

if(MSVC)
    target_compile_options(NexusArmStudio PRIVATE /W4 /permissive-)
endif()

target_link_libraries(NexusArmStudio PRIVATE
    ws2_32
    comctl32
    gdi32
    user32
    shell32
)
