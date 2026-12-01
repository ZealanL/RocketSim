cmake_minimum_required(VERSION 3.21)
project(rocketgpu_parity_reference LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(ROCKETGPU_SOURCE_DIR "" CACHE PATH "Path to the pinned RocketGPU source tree")
if (NOT ROCKETGPU_SOURCE_DIR)
    message(FATAL_ERROR "Set -DROCKETGPU_SOURCE_DIR=/path/to/RocketGPU")
endif()

# The reference is the strict CPU profile: portable scalar code, no CUDA, no
# ispc, no native CPU tuning, and no PGO. These settings define the fixture
# bits. Do not change them for fixture builds.
set(ROCKETGPU_USE_CUDA OFF CACHE BOOL "" FORCE)
set(ROCKETGPU_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
set(ROCKETGPU_BUILD_BENCH OFF CACHE BOOL "" FORCE)
set(ROCKETGPU_BUILD_RUST OFF CACHE BOOL "" FORCE)

# A CPU comparison build uses the fast RocketGPU CPU profile: native CPU
# tuning, and ispc when it is installed. Its traces are for path comparison
# only. Do not use them as fixtures.
option(ROCKETGPU_PARITY_CPU_COMPARISON
    "Build the fast CPU profile for comparison, not for fixtures" OFF)
if (ROCKETGPU_PARITY_CPU_COMPARISON)
    message(WARNING "RocketGPU parity: CPU comparison profile is ON; its traces are not fixtures")
    set(ROCKETGPU_CPU_ISPC ON CACHE BOOL "" FORCE)
    set(ROCKETGPU_NATIVE_ARCH ON CACHE BOOL "" FORCE)
else()
    set(ROCKETGPU_CPU_ISPC OFF CACHE BOOL "" FORCE)
    set(ROCKETGPU_NATIVE_ARCH OFF CACHE BOOL "" FORCE)
    set(ROCKETGPU_PGO OFF CACHE STRING "" FORCE)
    set(ROCKETGPU_PGO_PROFILE "" CACHE PATH "" FORCE)
endif()

add_subdirectory(${ROCKETGPU_SOURCE_DIR} ${CMAKE_BINARY_DIR}/rocketgpu EXCLUDE_FROM_ALL)

add_executable(rg_parity_reference rg_parity_reference.cpp)
target_link_libraries(rg_parity_reference PRIVATE rocketgpu)
target_compile_options(rg_parity_reference PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>)

if (NOT ROCKETGPU_PARITY_CPU_COMPARISON)
    target_compile_definitions(rg_parity_reference PRIVATE
        ROCKETGPU_PARITY_STRICT_CPU=1)
endif()

add_executable(rg_local_frames EXCLUDE_FROM_ALL rg_local_frames.cpp)
target_link_libraries(rg_local_frames PRIVATE rocketgpu)
target_compile_options(rg_local_frames PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>)

# State worker for the RLPR exact metric. The Rust metric starts one process
# per recording job. It uses the same strict portable scalar CPU profile.
add_executable(rg_rlpr_worker EXCLUDE_FROM_ALL rg_rlpr_worker.cpp)
target_link_libraries(rg_rlpr_worker PRIVATE rocketgpu)
target_compile_options(rg_rlpr_worker PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>)

if (NOT ROCKETGPU_PARITY_CPU_COMPARISON)
    target_compile_definitions(rg_rlpr_worker PRIVATE
        ROCKETGPU_PARITY_STRICT_CPU=1)
endif()
