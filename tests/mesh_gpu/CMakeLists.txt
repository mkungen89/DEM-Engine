# SPDX-License-Identifier: BSD-3-Clause
cmake_minimum_required(VERSION 3.18)
project(DEMEMeshTests LANGUAGES NONE)

# Configure independently of the CUDA-only solver. Call hipcc directly so Windows builds
# do not need CMake's native HIP language support.
set(DEME_MESH_BACKEND "CUDA" CACHE STRING "Mesh test backend (CUDA or HIP)")
set_property(CACHE DEME_MESH_BACKEND PROPERTY STRINGS CUDA HIP)
set(DEME_MESH_ARCH "" CACHE STRING "Single GPU target, e.g. sm_86 or gfx1100")
get_filename_component(src "${CMAKE_CURRENT_SOURCE_DIR}/../../src" ABSOLUTE)
set(flags -std=c++17 "-I${src}")
if(DEME_MESH_BACKEND STREQUAL "HIP")
    find_program(DEME_HIPCC NAMES hipcc hipcc.bat HINTS "$ENV{HIP_PATH}/bin" REQUIRED)
    set(compiler "${DEME_HIPCC}")
    list(APPEND flags -x hip -DDEME_MESH_USE_HIP)
    if(DEME_MESH_ARCH)
        list(APPEND flags "--offload-arch=${DEME_MESH_ARCH}")
    endif()
elseif(DEME_MESH_BACKEND STREQUAL "CUDA")
    find_program(DEME_NVCC NAMES nvcc HINTS "$ENV{CUDA_PATH}/bin" REQUIRED)
    set(compiler "${DEME_NVCC}")
    if(DEME_MESH_ARCH)
        list(APPEND flags "-arch=${DEME_MESH_ARCH}")
    endif()
else()
    message(FATAL_ERROR "DEME_MESH_BACKEND must be CUDA or HIP")
endif()

set(test_source "${CMAKE_CURRENT_SOURCE_DIR}/mesh_test.cu")
set(mesh_source "${src}/algorithms/DEMMeshDeformation.cu")
set(headers
    "${src}/algorithms/DEMMeshDeformation.h"
    "${src}/algorithms/DEMMeshPatchCenter.h"
)
if(DEME_MESH_BACKEND STREQUAL "CUDA")
    list(APPEND headers
        "${src}/core/utils/Logger.hpp"
        "${src}/core/utils/BaseClasses.hpp"
        "${src}/core/utils/CudaDebugSync.hpp"
    )
endif()
# Include the configuration in the output path. Makefile generators otherwise reuse binaries
# when the user reconfigures an existing build directory for a different GPU.
set(binary_dir "${CMAKE_CURRENT_BINARY_DIR}/${DEME_MESH_BACKEND}-${DEME_MESH_ARCH}")
file(MAKE_DIRECTORY "${binary_dir}")
enable_testing()

# Host and device checks are separate targets so build machines can run just the host math.
foreach(kind IN ITEMS host device)
    set(name "mesh_${kind}")
    set(output "${binary_dir}/${name}")
    if(WIN32)
        string(APPEND output ".exe")
    endif()
    if(kind STREQUAL "host")
        set(inputs "${test_source}")
        set(extra -DDEME_MESH_HOST_ONLY)
    else()
        set(inputs "${test_source}" "${mesh_source}")
        set(extra "")
    endif()
    add_custom_command(OUTPUT "${output}"
        COMMAND "${compiler}" ${flags} ${extra} ${inputs} -o "${output}"
        DEPENDS ${inputs} ${headers} "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt"
        VERBATIM
    )
    add_custom_target(build_${name} ALL DEPENDS "${output}")
    add_test(NAME ${name} COMMAND "${output}")
endforeach()
