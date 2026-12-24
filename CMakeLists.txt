cmake_minimum_required(VERSION 3.22)

project(CudaMandelbrot LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

add_executable(hello hello_world.cu)

enable_testing()
add_subdirectory(mandelbrot)
add_subdirectory(SLAM)
