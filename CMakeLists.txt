cmake_minimum_required(VERSION 3.16)
project(spatial_partitioning_engine LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(spatial_bench main.cpp)
target_include_directories(spatial_bench PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(spatial_bench PRIVATE SPATIAL_HEADLESS_ONLY)

add_executable(spatial_tests tests/test_quadtree.cpp)
target_include_directories(spatial_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

if(MSVC)
    target_compile_options(spatial_bench PRIVATE /W4 /WX)
    target_compile_options(spatial_tests PRIVATE /W4 /WX)
else()
    target_compile_options(spatial_bench PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_compile_options(spatial_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

enable_testing()
add_test(NAME quadtree_correctness COMMAND spatial_tests)

find_package(raylib QUIET)
if(raylib_FOUND)
    add_executable(spatial_engine main.cpp)
    target_include_directories(spatial_engine PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(spatial_engine PRIVATE raylib)
endif()
