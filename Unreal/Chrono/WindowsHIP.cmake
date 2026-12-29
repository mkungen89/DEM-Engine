# The Windows SDK supports hipcc, but not enable_language(HIP). Compile the two
# upstream kernel translation units directly. Use the same MSVC runtime as Chrono.
if(NOT WIN32 OR NOT MSVC OR NOT HIP_ARCH MATCHES "^gfx[0-9a-f]+$")
    message(FATAL_ERROR "Use a Windows x64 MSVC developer prompt and specify HIP_ARCH, e.g. gfx1100")
endif()
set(sdk "$ENV{HIP_PATH}")
file(TO_CMAKE_PATH "${sdk}" sdk)
find_program(hipcc NAMES hipcc.bat hipcc HINTS "${sdk}/bin" REQUIRED)
find_library(hipruntime NAMES amdhip64 amdhip64_7 amdhip64_6 HINTS "${sdk}/lib" REQUIRED)
find_path(hipheaders hip/hip_runtime.h HINTS "${sdk}/include" REQUIRED)
find_path(hipcub hipcub/hipcub.hpp HINTS "${sdk}/include" "$ENV{HIP_PRIMITIVES_INCLUDE}" REQUIRED)
find_path(rocprim rocprim/rocprim.hpp HINTS "${sdk}/include" "$ENV{HIP_PRIMITIVES_INCLUDE}" REQUIRED)
find_path(rocthrust thrust/functional.h HINTS "${sdk}/include" "$ENV{HIP_PRIMITIVES_INCLUDE}" NO_DEFAULT_PATH REQUIRED)
set(dem "${CHRONO_SRC}/src/chrono_dem")
configure_file("${dem}/ChConfigDem.h.in" "${CMAKE_CURRENT_BINARY_DIR}/chrono_dem/ChConfigDem.h" @ONLY)
add_library(WinHIP INTERFACE)
target_include_directories(WinHIP INTERFACE "${hipheaders}" "${hipcub}" "${rocprim}" "${rocthrust}"
    "${CMAKE_CURRENT_BINARY_DIR}" "${CHRONO_BUILD}" "${CHRONO_SRC}/src")
target_compile_definitions(WinHIP INTERFACE CHRONO_HAS_HIP CHRONO_USE_HIP __HIP_PLATFORM_AMD__ NOMINMAX)
target_link_libraries(WinHIP INTERFACE "${hipruntime}")
set(objects)
foreach(source IN ITEMS ChDemSMC ChDemSMCtrimesh)
    set(obj "${CMAKE_CURRENT_BINARY_DIR}/${source}-${HIP_ARCH}.obj")
    add_custom_command(OUTPUT "${obj}"
        COMMAND "${hipcc}" -x hip -std=c++17 -O2 -fms-runtime-lib=dll "--offload-arch=${HIP_ARCH}"
            -DCHRONO_HAS_HIP -DCHRONO_USE_HIP -D__HIP_PLATFORM_AMD__ -DNOMINMAX
            "-I${CMAKE_CURRENT_BINARY_DIR}" "-I${CHRONO_BUILD}" "-I${CHRONO_SRC}/src"
            "-I${CHRONO_SRC}/src/chrono_thirdparty" "-I${EIGEN3_INCLUDE_DIR}"
            "-I${hipheaders}" "-I${hipcub}" "-I${rocprim}" "-I${rocthrust}"
            -c "${dem}/gpu/${source}.cu" -o "${obj}"
        DEPENDS "${dem}/gpu/${source}.cu" "${CMAKE_CURRENT_LIST_FILE}" VERBATIM)
    set_source_files_properties("${obj}" PROPERTIES EXTERNAL_OBJECT TRUE GENERATED TRUE)
    list(APPEND objects "${obj}")
endforeach()
add_library(Chrono_dem SHARED ${objects} "${dem}/physics/ChSystemDem.cpp"
    "${dem}/physics/ChSystemDem_impl.cpp" "${dem}/physics/ChSystemDemMesh_impl.cpp")
target_compile_features(Chrono_dem PRIVATE cxx_std_17)
target_compile_definitions(Chrono_dem PRIVATE CH_API_COMPILE_DEM)
target_compile_options(Chrono_dem PRIVATE /bigobj /wd4996)
target_link_libraries(Chrono_dem PRIVATE Chrono::Chrono_core WinHIP)
add_library(Chrono::Chrono_dem ALIAS Chrono_dem)
set(CHRONO_DEM_GPU_BACKEND HIP)
