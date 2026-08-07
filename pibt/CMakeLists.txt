cmake_minimum_required(VERSION 3.16)
project(pibt_mapd_baseline LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_subdirectory(pibt2)

add_executable(pibt_mapd mapd_scen.cpp)
target_link_libraries(pibt_mapd PRIVATE lib-mapf)
