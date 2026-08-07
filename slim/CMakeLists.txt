cmake_minimum_required(VERSION 3.16)
project(slim_mapd LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_library(slim_core STATIC
    src/algorithms/destroy_operator.cpp
    src/algorithms/path_planner.cpp
    src/algorithms/repair_operator.cpp
    src/core/agent.cpp
    src/environment/grid_map.cpp
    src/utils/movingai_loader.cpp
    src/utils/poisson_task_generator.cpp
)
target_include_directories(slim_core PUBLIC include)
target_link_libraries(slim_core PUBLIC Threads::Threads)

if(MSVC)
    target_compile_options(slim_core PRIVATE /O2 /W4 /utf-8)
else()
    target_compile_options(slim_core PRIVATE -O3 -Wall -Wextra -pedantic)
endif()

add_executable(slim_mapd src/main.cpp)
target_link_libraries(slim_mapd PRIVATE slim_core)

enable_testing()
add_executable(test_service_time tests/test_service_time.cpp)
target_include_directories(test_service_time PRIVATE include)
add_test(NAME service_time_definition COMMAND test_service_time)
