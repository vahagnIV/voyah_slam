cmake_minimum_required(VERSION 3.15)
project(test_package CXX)

find_package(voyahslam REQUIRED CONFIG)

add_executable(test_package main.cpp)
target_compile_features(test_package PRIVATE cxx_std_20)
target_link_libraries(test_package PRIVATE voyahslam::voyahslam)

# A package built with the Conan option with_grpc (the recipe's test_package
# passes it): the opt-in component voyahslam::voyah_grpc must link and serve.
if(VOYAHSLAM_TEST_GRPC)
    target_link_libraries(test_package PRIVATE voyahslam::voyah_grpc)
    target_compile_definitions(test_package PRIVATE VOYAHSLAM_TEST_GRPC)
endif()
