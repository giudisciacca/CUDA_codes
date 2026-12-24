cmake_minimum_required(VERSION 3.22)

project(Slam LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

enable_testing()

add_library(slam STATIC src/dataset.cpp src/png.cpp)
target_include_directories(slam PUBLIC include)
target_compile_options(slam PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra>)

add_executable(load_dataset apps/load_dataset.cpp)
target_link_libraries(load_dataset PRIVATE slam)

add_executable(test_dataset tests/test_dataset.cpp)
target_link_libraries(test_dataset PRIVATE slam)
add_test(NAME dataset COMMAND test_dataset ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures)
