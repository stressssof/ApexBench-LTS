cmake_minimum_required(VERSION 3.20)
project(ApexBenchLTS VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(apexbench_core STATIC
    src/json_io.cpp
    src/solver.cpp
)

target_include_directories(apexbench_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party
)

if(MSVC)
    target_compile_options(apexbench_core PRIVATE /W4 /permissive-)
else()
    target_compile_options(apexbench_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(apexbench_lts
    src/main.cpp
)

target_link_libraries(apexbench_lts PRIVATE apexbench_core)

if(MSVC)
    target_compile_options(apexbench_lts PRIVATE /W4 /permissive-)
else()
    target_compile_options(apexbench_lts PRIVATE -Wall -Wextra -Wpedantic)
endif()