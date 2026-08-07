cmake_minimum_required(VERSION 3.16)
project(slim_supplement LANGUAGES CXX)

enable_testing()

option(BUILD_PIBT_BASELINE "Build the PIBT/TP baseline" ON)
option(BUILD_LNS_WPBS_BASELINE "Build the reproduced LNS-wPBS baseline" ON)
option(BUILD_RMCA_BASELINE "Build the RMCA baseline (requires Boost)" OFF)

add_subdirectory(slim)

if(BUILD_PIBT_BASELINE)
    add_subdirectory(baselines/pibt)
endif()

if(BUILD_LNS_WPBS_BASELINE)
    add_subdirectory(baselines/lns_wpbs)
endif()

if(BUILD_RMCA_BASELINE)
    add_subdirectory(baselines/rmca)
endif()
