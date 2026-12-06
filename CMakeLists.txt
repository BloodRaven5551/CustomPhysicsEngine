cmake_minimum_required(VERSION 3.20)

project(CustomPhysicsEngine VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(SDL2 REQUIRED)

add_executable(CustomPhysicsEngine
    src/main.cpp
)

target_include_directories(CustomPhysicsEngine
    PRIVATE include
)

target_link_libraries(CustomPhysicsEngine
    PRIVATE SDL2::SDL2
)