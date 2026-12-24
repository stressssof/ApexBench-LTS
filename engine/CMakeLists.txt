cmake_minimum_required(VERSION 3.20)
project(ApexBenchLTS LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_executable(apexbench_engine
    src/main.cpp
    src/io.cpp
    src/solver.cpp
)

target_include_directories(apexbench_engine
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_include_directories(apexbench_engine
    SYSTEM PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party
)

if(MSVC)
    target_compile_options(apexbench_engine PRIVATE /W4 /permissive-)
else()
    target_compile_options(apexbench_engine PRIVATE -Wall -Wextra -Wpedantic)
endif()