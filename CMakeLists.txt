cmake_minimum_required(VERSION 3.25)
project(KinectFusion LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
 
include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
 
FetchContent_Declare(
  eigen
  GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
  GIT_TAG        3.4.0
  GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(eigen)
set(Eigen3_DIR "${eigen_BINARY_DIR}" CACHE PATH "" FORCE)
set(BUILD_TESTING            OFF CACHE BOOL "" FORCE)
set(BUILD_EXAMPLES           OFF CACHE BOOL "" FORCE)
set(BUILD_BENCHMARKS         OFF CACHE BOOL "" FORCE)
set(BUILD_DOCUMENTATION      OFF CACHE BOOL "" FORCE)
set(PROVIDE_UNINSTALL_TARGET OFF CACHE BOOL "" FORCE)
 
set(MINIGLOG      ON  CACHE BOOL "" FORCE)
set(GFLAGS        OFF CACHE BOOL "" FORCE)
set(SUITESPARSE   OFF CACHE BOOL "" FORCE)
set(CXSPARSE      OFF CACHE BOOL "" FORCE)
set(LAPACK        OFF CACHE BOOL "" FORCE)
set(EIGENSPARSE   ON  CACHE BOOL "" FORCE)
set(USE_CUDA      OFF CACHE BOOL "" FORCE)
 
FetchContent_Declare(
  ceres
  GIT_REPOSITORY https://github.com/ceres-solver/ceres-solver.git
  GIT_TAG        2.2.0
  GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(ceres)

add_library(stb INTERFACE)
target_include_directories(stb INTERFACE ${CMAKE_SOURCE_DIR}/third_party/stb)

add_library(kinfu_core
  src/core/image_io.cpp
  src/core/pipeline.cpp
  src/cpu/cpu_backend.cpp
)
target_include_directories(kinfu_core PUBLIC include)
target_link_libraries(kinfu_core PUBLIC Eigen3::Eigen Ceres::ceres stb)
 
add_executable(kinfu_run apps/main.cpp)
target_link_libraries(kinfu_run PRIVATE kinfu_core)