# ------------------------------------------------------------------------------
# Additional include paths and libraries
# ------------------------------------------------------------------------------

# INCLUDE_DIRECTORIES(${ProjectIncludeRoot})

SET(LIBRARIES
		simulator_multi_gpu
)

# ------------------------------------------------------------------------------
# List of all executables
# ------------------------------------------------------------------------------

SET(DEMOS
		DEMdemo_Repose
		DEMdemo_Repose2D
		DEMdemo_ContactChain
		DEMdemo_Plow
		DEMdemo_Sieve
		DEMdemo_SingleSphereCollide
		DEMdemo_MeshCollide
		DEMdemo_MeshFalling
		DEMdemo_TestPack
		DEMdemo_TestRestart
		DEMdemo_RotatingDrum
		DEMdemo_Centrifuge
		DEMdemo_DrumCubes
		DEMdemo_DrumCubesSmall
		DEMdemo_ResponseAngleMesh
		DEMdemo_GameOfLife
		DEMdemo_BallDrop
		DEMdemo_BallDrop2D
		DEMdemo_Mixer
		DEMdemo_MixerCubes
		DEMdemo_PolydisperseGeneration
		DEMdemo_RoverWheel
		DEMdemo_GRCPrep_Part1
		DEMdemo_GRCPrep_Part2
		DEMdemo_GRCPrep_Part3
		DEMdemo_PlateSinkage
		DEMdemo_ConePenetration
		DEMdemo_Shake
		DEMdemo_WheelDP
		DEMdemo_WheelDPSimplified
		DEMdemo_WheelSlopeSlip
		DEMdemo_Indentation
		DEMdemo_SolarSystem
		DEMdemo_Electrostatic
		DEMdemo_FlexibleMesh
		DEMdemo_HopperSphereCylinder
		DEMdemo_HopperSphereMeshedCylinder
		DEMdemo_FractureBox
)

# ------------------------------------------------------------------------------
option(DEME_BUILD_UE_CAPTURE "Build the optional UE particle recording demo" OFF)
if(DEME_BUILD_UE_CAPTURE)
    list(APPEND DEMOS DEMdemo_UECapture)
endif()

# Optional development bridge uses build-tree data and kernels beside the original solver.
option(DEME_BUILD_UE_SOLVER "Build the live UE DEMSolver bridge" OFF)
if(DEME_BUILD_UE_SOLVER)
    add_executable(SolverPour "${PROJECT_SOURCE_DIR}/Unreal/Native/SolverPour.cpp")
    target_link_libraries(SolverPour PRIVATE simulator_multi_gpu)
    target_compile_features(SolverPour PRIVATE cxx_std_17)
    add_dependencies(SolverPour sync_kernels)
    add_library(DemeSolver SHARED "${PROJECT_SOURCE_DIR}/Unreal/Native/SolverBridge.cpp")
    target_link_libraries(DemeSolver PRIVATE simulator_multi_gpu)
    target_compile_features(DemeSolver PRIVATE cxx_std_17)
    add_dependencies(DemeSolver sync_kernels)
    if(WIN32)
        add_custom_command(TARGET DemeSolver POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:DEMERuntimeDataHelper>" "$<TARGET_FILE_DIR:DemeSolver>"
            VERBATIM)
    endif()
endif()

# Add all executables
# ------------------------------------------------------------------------------

message(STATUS "Demo programs for DEM solver...")

FOREACH(PROGRAM ${DEMOS})
		
		message(STATUS "...add ${PROGRAM}")

		add_executable(${PROGRAM}  "${PROGRAM}.cpp")

		set_target_properties(
			${PROGRAM} PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/${DEME_INSTALL_DEMO}"
		)

		if(WIN32)
			# set_property(TARGET ${PROGRAM} 
			# 	PROPERTY VS_DEBUGGER_ENVIRONMENT "PATH=$<TARGET_FILE_DIR:DEMERuntimeDataHelper_install>;%PATH%"
			# )
			# set_property(TARGET ${PROGRAM} 
			# 	PROPERTY VS_DEBUGGER_ENVIRONMENT "PATH=$<TARGET_FILE_DIR:DEMERuntimeDataHelper>;%PATH%"
			# )
			add_custom_command(TARGET ${PROGRAM} POST_BUILD
                       COMMAND ${CMAKE_COMMAND} -E copy_if_different
                       "$<TARGET_FILE_DIR:DEMERuntimeDataHelper_install>/DEMERuntimeDataHelper_install.dll"
					   "$<TARGET_FILE_DIR:DEMERuntimeDataHelper_install>/DEMERuntimeDataHelper.dll"
                       "$<TARGET_FILE_DIR:${PROGRAM}>")
		endif()
		
		source_group("" FILES "${PROGRAM}.cpp")
		
		target_link_libraries(${PROGRAM} 
			PUBLIC ${LIBRARIES}
			PUBLIC ${EXTERNAL_LIBRARIES}
		)
		if(DEME_BUILD_VISUALIZER AND
		   (PROGRAM STREQUAL "DEMdemo_SingleSphereCollide" OR PROGRAM STREQUAL "DEMdemo_MeshCollide" OR
		    PROGRAM STREQUAL "DEMdemo_MeshFalling"))
			target_link_libraries(${PROGRAM} PUBLIC DEMEVisualizer)
			target_compile_definitions(${PROGRAM} PRIVATE DEME_HAS_VISUALIZER=1)
		endif()
		
		add_dependencies(${PROGRAM} ${LIBRARIES})
		add_dependencies(${PROGRAM} sync_kernels)

		if (CXXSTD_SUPPORTED)
			set_target_properties(
				${PROGRAM} PROPERTIES
				CXX_STANDARD ${CXXSTD_SUPPORTED}
			)
		endif()

		# install(TARGETS ${PROGRAM} DESTINATION ${DEME_INSTALL_DEMO})

ENDFOREACH(PROGRAM)

# ------------------------------------------------------------------------------
# Add modular tests subdirectory
# ------------------------------------------------------------------------------

add_subdirectory(ModularTests)
