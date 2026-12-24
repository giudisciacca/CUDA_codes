cmake_minimum_required(VERSION 3.22)

project(Mandelbrot LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

add_executable(mandelbrot_cpu mandelbrot.cpp)
add_executable(mandelbrot_gpu mandlebrot.cu)
