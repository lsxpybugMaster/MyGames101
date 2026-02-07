cmake_minimum_required (VERSION 3.20)
project (Transformation)

find_package(Eigen3 REQUIRED)

#include_directories("D:\\Game\\Games101\\Eigen3\\include")
include_directories($ENV{EIGEN3_INCLUDE_DIR}) #注意必须使用系统环境变量ENV

add_executable (Transformation main.cpp)
#target_link_libraries(Transformation Eigen3::Eigen)