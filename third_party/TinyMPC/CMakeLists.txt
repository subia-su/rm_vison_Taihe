cmake_minimum_required(VERSION 3.15)
project(tinympc VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Keep the upstream Eigen snapshot next to TinyMPC so the control package has
# no build-time dependency on files outside this repository.
include_directories(include/Eigen)

add_subdirectory(src/tinympc)
