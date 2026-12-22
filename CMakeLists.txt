cmake_minimum_required(VERSION 3.25)
project(KinectFusion LANGUAGES C CXX)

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

add_library(stb INTERFACE)
target_include_directories(stb INTERFACE ${CMAKE_SOURCE_DIR}/third_party/stb)

add_library(kinfu_core
  src/core/camera.cpp
  src/core/config.cpp
  src/core/image_io.cpp
  src/core/pipeline.cpp
  src/core/tum_dataset_source.cpp
  src/core/volume.cpp
  src/cpu/cpu_backend.cpp
  src/cpu/preprocessing.cpp
  src/cpu/tsdf.cpp
)
target_include_directories(kinfu_core PUBLIC include)
target_link_libraries(kinfu_core PUBLIC Eigen3::Eigen stb)

add_executable(kinfu_run apps/main.cpp)
target_link_libraries(kinfu_run PRIVATE kinfu_core)

option(KINFU_BUILD_TESTS "Build KinectFusion CPU tests" ON)
if(KINFU_BUILD_TESTS)
  enable_testing()
  add_executable(cpu_preprocessing_test tests/cpu_preprocessing_test.cpp)
  target_link_libraries(cpu_preprocessing_test PRIVATE kinfu_core)
  target_compile_definitions(cpu_preprocessing_test PRIVATE
    KINFU_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
  )
  add_test(NAME cpu_preprocessing_test COMMAND cpu_preprocessing_test)

  add_executable(cpu_tsdf_test tests/cpu_tsdf_test.cpp)
  target_link_libraries(cpu_tsdf_test PRIVATE kinfu_core)
  target_compile_definitions(cpu_tsdf_test PRIVATE
    KINFU_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
  )
  add_test(NAME cpu_tsdf_test COMMAND cpu_tsdf_test)
endif()

# ---- Vulkan ----

find_package(Vulkan REQUIRED COMPONENTS glslc)

set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL        OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
  glfw
  GIT_REPOSITORY https://github.com/glfw/glfw.git
  GIT_TAG        3.4
  GIT_SHALLOW    TRUE
)
FetchContent_Declare(
  volk
  GIT_REPOSITORY https://github.com/zeux/volk.git
  GIT_TAG        vulkan-sdk-1.4.363.0
  GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(glfw volk)

# Compile shaders/*.vert|frag|comp to build/shaders/*.spv
set(SHADER_DIR ${CMAKE_BINARY_DIR}/shaders)
file(GLOB SHADER_SOURCES ${CMAKE_SOURCE_DIR}/shaders/*.vert ${CMAKE_SOURCE_DIR}/shaders/*.frag ${CMAKE_SOURCE_DIR}/shaders/*.comp)
foreach(SRC ${SHADER_SOURCES})
  get_filename_component(NAME ${SRC} NAME)
  set(SPV ${SHADER_DIR}/${NAME}.spv)
  add_custom_command(
    OUTPUT ${SPV}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${SHADER_DIR}
    COMMAND Vulkan::glslc --target-env=vulkan1.3 ${SRC} -o ${SPV}
    DEPENDS ${SRC}
  )
  list(APPEND SHADER_BINARIES ${SPV})
endforeach()
add_custom_target(shaders ALL DEPENDS ${SHADER_BINARIES})

add_library(kinfu_vk
  src/vk/context.cpp
  src/vk/swapchain.cpp
  src/vk/pipeline.cpp
)
target_include_directories(kinfu_vk PUBLIC include)
target_link_libraries(kinfu_vk PUBLIC volk::volk glfw)
target_compile_definitions(kinfu_vk PRIVATE SHADER_DIR="${SHADER_DIR}")
add_dependencies(kinfu_vk shaders)

add_executable(triangle apps/triangle.cpp)
target_link_libraries(triangle PRIVATE kinfu_vk)