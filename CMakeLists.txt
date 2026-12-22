cmake_minimum_required(VERSION 3.15...4.0)

project(refx VERSION 0.2.4
             DESCRIPTION "refx - Compile-time safe C++ library for accurate coordinate transformations and navigation in mobile robotics."
             LANGUAGES CXX)

# Compiler extensions
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if (CMAKE_CXX_COMPILER_ID MATCHES "Clang" OR CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Enable math constants (M_PI, M_PI_2, etc.) on MSVC/Windows.
# Only needed by the tests and examples of this repository: the library headers do not use M_PI.
if (MSVC OR WIN32)
    add_compile_definitions(_USE_MATH_DEFINES)
endif()

# Enable/disable Eigen detection
set(REFX_ENABLE_EIGEN_DETECTION ON CACHE BOOL "Enable the dection of Eigen3 library")
 
add_subdirectory(src)


# Testing
if(CMAKE_PROJECT_NAME STREQUAL PROJECT_NAME)
    include(CTest)
endif()

if(CMAKE_PROJECT_NAME STREQUAL PROJECT_NAME AND BUILD_TESTING)
    add_subdirectory(test)
endif()

