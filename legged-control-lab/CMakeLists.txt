cmake_minimum_required(VERSION 3.24)
project(legged_control_lab LANGUAGES CXX)

add_executable(planar_leg_demo
    apps/planar_leg_demo.cpp
    src/planar_leg.cpp
)
target_include_directories(planar_leg_demo PRIVATE include)
target_compile_features(planar_leg_demo PRIVATE cxx_std_17)