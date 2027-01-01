cmake_minimum_required(VERSION 3.20)

option(CGCS_ENABLE_MKL "Enable Intel oneMKL and PARDISO" ON)
if(CGCS_ENABLE_MKL)
    list(APPEND VCPKG_MANIFEST_FEATURES "mkl")
endif()

project(GeneralTensegrityNative VERSION 0.12.1 LANGUAGES CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL OpenGLWidgets Network Xml)
add_executable(cgcs_release_tests EXCLUDE_FROM_ALL tests/ReleaseTests.cpp)
target_include_directories(cgcs_release_tests PRIVATE src)
target_link_libraries(cgcs_release_tests PRIVATE Qt6::Core Qt6::Network)
if(MSVC)
    target_compile_options(cgcs_release_tests PRIVATE /utf-8 /permissive- /Zc:__cplusplus)
endif()
find_package(fcl CONFIG REQUIRED)
set(GT_VCPKG_RUNTIME_DLLS)
# GeometryWorkbench uses the solid kernel even outside IGES import.
find_package(OpenCASCADE CONFIG REQUIRED)

set(GT_CASADI_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/include")
set(GT_CASADI_RELEASE_LIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/lib")
set(GT_CASADI_RELEASE_BIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/bin")
set(GT_CASADI_DEBUG_LIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/debug/lib")
set(GT_CASADI_DEBUG_BIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/debug/bin")

if(CMAKE_BUILD_TYPE STREQUAL "Debug" AND EXISTS "${GT_CASADI_DEBUG_LIB_DIR}/casadi.lib")
    set(GT_CASADI_LIB_DIR "${GT_CASADI_DEBUG_LIB_DIR}")
    set(GT_CASADI_BIN_DIR "${GT_CASADI_DEBUG_BIN_DIR}")
else()
    set(GT_CASADI_LIB_DIR "${GT_CASADI_RELEASE_LIB_DIR}")
    set(GT_CASADI_BIN_DIR "${GT_CASADI_RELEASE_BIN_DIR}")
endif()

file(GLOB GT_CASADI_RUNTIME_DLLS "${GT_CASADI_BIN_DIR}/casadi*.dll")

# Local copy, not in git (89 MB). The membrane mesher loads it from the exe folder.
option(CGCS_USE_GMSH_DLL "Use in-process Gmsh DLL instead of the standalone CLI (separate licensing)" OFF)
set(GT_GMSH_RUNTIME_DLL "${CMAKE_CURRENT_SOURCE_DIR}/external/gmsh/gmsh-4.15.dll")
if(CGCS_USE_GMSH_DLL AND EXISTS "${GT_GMSH_RUNTIME_DLL}")
    list(APPEND GT_VCPKG_RUNTIME_DLLS "${GT_GMSH_RUNTIME_DLL}")
    message(STATUS "Gmsh runtime enabled from ${GT_GMSH_RUNTIME_DLL}")
elseif(CGCS_USE_GMSH_DLL)
    message(FATAL_ERROR "In-process Gmsh was requested but its DLL is absent")
else()
    message(STATUS "Membrane meshing: standalone Gmsh CLI with TQMesh fallback")
endif()

set(GT_LOCAL_EIGEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/include/eigen3")
if(EXISTS "${GT_LOCAL_EIGEN_DIR}/Eigen/Core")
    add_library(gt_eigen INTERFACE)
    target_include_directories(gt_eigen INTERFACE "${GT_LOCAL_EIGEN_DIR}")
    message(STATUS "Using vendored Eigen from ${GT_LOCAL_EIGEN_DIR}")
else()
    find_package(Eigen3 CONFIG REQUIRED)
    add_library(gt_eigen INTERFACE)
    target_link_libraries(gt_eigen INTERFACE Eigen3::Eigen)
    message(STATUS "Using Eigen from package manager / system installation")
endif()

add_library(gt_math_backend INTERFACE)
target_link_libraries(gt_math_backend INTERFACE gt_eigen)

find_package(spectra CONFIG REQUIRED)

list(APPEND CMAKE_PREFIX_PATH
    "${CMAKE_CURRENT_SOURCE_DIR}/external/highs"
    "${CMAKE_CURRENT_SOURCE_DIR}/external/build/highs-release"
)
find_package(highs CONFIG QUIET)
if(highs_FOUND)
    message(STATUS "HiGHS enabled for linear programming")
else()
    message(STATUS "HiGHS not found; sensitivity-based LP section refinement will be disabled")
endif()

if(CGCS_ENABLE_MKL)
    set(MKL_INTERFACE "ilp64")
    set(MKL_LINK "dynamic")
    set(MKL_THREADING "intel_thread")
    find_package(MKL CONFIG REQUIRED)
endif()
if(CGCS_ENABLE_MKL AND MKL_FOUND)
    target_compile_definitions(gt_math_backend INTERFACE
        EIGEN_USE_MKL_ALL
        EIGEN_USE_PARDISO
        MKL_ILP64
        GT_HAS_MKL_PARDISO
    )
    target_link_libraries(gt_math_backend INTERFACE MKL::MKL)
    message(STATUS "Intel MKL enabled for Eigen linear algebra")
else()
    message(STATUS "Using Eigen kernels (oneMKL disabled)")
endif()

set(GT_OPENCASCADE_TARGETS)
if(OpenCASCADE_FOUND)
    set(GT_OPENCASCADE_REQUIRED_LIBRARIES
        TKernel
        TKMath
        TKG2d
        TKG3d
        TKGeomBase
        TKBRep
        TKGeomAlgo
        TKTopAlgo
        TKMesh
        TKPrim
        TKBO
        TKBool
        TKFillet
        TKOffset
        TKShHealing
        TKDE
        TKXSBase
        TKDEIGES
    )
    foreach(_occ_target IN ITEMS
        ${GT_OPENCASCADE_REQUIRED_LIBRARIES}
    )
        if(TARGET ${_occ_target})
            list(APPEND GT_OPENCASCADE_TARGETS ${_occ_target})
        endif()
    endforeach()
    list(LENGTH GT_OPENCASCADE_TARGETS _occ_target_count)
    list(LENGTH GT_OPENCASCADE_REQUIRED_LIBRARIES _occ_required_count)
    if(_occ_target_count EQUAL _occ_required_count)
        message(STATUS "OpenCASCADE enabled for CAD import")
        set(GT_OPENCASCADE_RUNTIME_DLL_NAMES
            TKernel.dll
            TKMath.dll
            TKG2d.dll
            TKG3d.dll
            TKGeomBase.dll
            TKBRep.dll
            TKGeomAlgo.dll
            TKTopAlgo.dll
            TKMesh.dll
            TKDE.dll
            TKXSBase.dll
            TKDEIGES.dll
            TKBO.dll
            TKBool.dll
            TKCAF.dll
            TKCDF.dll
            TKHLR.dll
            TKLCAF.dll
            TKPrim.dll
            TKFillet.dll
            TKOffset.dll
            TKService.dll
            TKShHealing.dll
            TKV3d.dll
            TKVCAF.dll
            TKXCAF.dll
            freetype.dll
            zlib1.dll
            bz2.dll
            libpng16.dll
            brotlidec.dll
            brotlicommon.dll
        )
        foreach(_occ_dll_name IN LISTS GT_OPENCASCADE_RUNTIME_DLL_NAMES)
            if(EXISTS "${OpenCASCADE_BINARY_DIR}/${_occ_dll_name}")
                list(APPEND GT_OPENCASCADE_RUNTIME_DLLS "${OpenCASCADE_BINARY_DIR}/${_occ_dll_name}")
            endif()
        endforeach()
        list(APPEND GT_VCPKG_RUNTIME_DLLS ${GT_OPENCASCADE_RUNTIME_DLLS})
        list(REMOVE_DUPLICATES GT_VCPKG_RUNTIME_DLLS)
    else()
        message(FATAL_ERROR "Required Open CASCADE targets are missing.")
        set(GT_OPENCASCADE_TARGETS)
    endif()
else()
    message(FATAL_ERROR "Open CASCADE is required for solid modeling")
endif()

if(DEFINED VCPKG_INSTALLED_DIR AND DEFINED VCPKG_TARGET_TRIPLET)
    if(CMAKE_BUILD_TYPE STREQUAL "Debug")
        set(_vcpkg_runtime_dir "${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/debug/bin")
    else()
        set(_vcpkg_runtime_dir "${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/bin")
    endif()
    set(GT_REQUIRED_VCPKG_RUNTIME_DLL_NAMES
        ccd.dll
        highs.dll
        libimalloc.dll
        libiomp5md.dll
        mkl_intel_thread.2.dll
        mkl_core.2.dll
        mkl_def.2.dll
        mkl_mc3.2.dll
        mkl_avx2.2.dll
        mkl_avx512.2.dll
        mkl_vml_def.2.dll
        mkl_vml_mc3.2.dll
        mkl_vml_avx2.2.dll
        mkl_vml_avx512.2.dll
    )
    if(NOT CGCS_ENABLE_MKL)
        list(FILTER GT_REQUIRED_VCPKG_RUNTIME_DLL_NAMES EXCLUDE REGEX "^(mkl_|libiomp|libimalloc)")
    endif()
    foreach(_vcpkg_dll_name IN LISTS GT_REQUIRED_VCPKG_RUNTIME_DLL_NAMES)
        if(EXISTS "${_vcpkg_runtime_dir}/${_vcpkg_dll_name}")
            list(APPEND GT_VCPKG_RUNTIME_DLLS "${_vcpkg_runtime_dir}/${_vcpkg_dll_name}")
        endif()
    endforeach()
    list(REMOVE_DUPLICATES GT_VCPKG_RUNTIME_DLLS)
endif()

file(GLOB_RECURSE GT_PROJECT_PUBLIC_HEADERS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.h"
)
file(GLOB_RECURSE GT_PROJECT_CPP_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
)

function(gt_copy_runtime_dlls target_name)
    set(_runtime_dlls
        ${GT_CASADI_RUNTIME_DLLS}
        ${GT_VCPKG_RUNTIME_DLLS}
    )

    # Ninja emits a post-build batch file. A single command containing all DLL
    # paths can exceed cmd.exe's line limit even in a normal Downloads folder.
    foreach(_dll IN LISTS _runtime_dlls)
        add_custom_command(TARGET ${target_name} POST_BUILD
            COMMAND "${CMAKE_COMMAND}" -E copy_if_different
                "${_dll}" "$<TARGET_FILE_DIR:${target_name}>"
            VERBATIM
        )
    endforeach()
endfunction()

function(gt_deploy_qt_runtime target_name)
    if(NOT WIN32)
        return()
    endif()

    get_target_property(_target_type ${target_name} TYPE)
    if(NOT _target_type STREQUAL "EXECUTABLE")
        return()
    endif()

    find_program(GT_WINDEPLOYQT_EXECUTABLE
        NAMES windeployqt windeployqt6
        HINTS "${Qt6_DIR}/../../../bin"
    )

    if(NOT GT_WINDEPLOYQT_EXECUTABLE)
        message(WARNING "windeployqt not found; Qt runtime files will need to be deployed manually.")
        return()
    endif()

    # Packaging requires Qt6Xml.dll even when the release linker drops its import.
    add_custom_command(TARGET ${target_name} POST_BUILD
        COMMAND "${GT_WINDEPLOYQT_EXECUTABLE}"
            --release
            --xml
            --no-compiler-runtime
            --no-opengl-sw
            --dir "$<TARGET_FILE_DIR:${target_name}>"
            "$<TARGET_FILE:${target_name}>"
        COMMENT "Deploying Qt runtime for ${target_name}"
        VERBATIM
    )
endfunction()

function(gt_copy_release_docs target_name)
    set(import_reader "${CMAKE_CURRENT_SOURCE_DIR}/build/import-reader-dist/cgcs_document_reader")
    if(EXISTS "${import_reader}/cgcs_document_reader.exe")
        add_custom_command(TARGET ${target_name} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_directory "${import_reader}" "$<TARGET_FILE_DIR:${target_name}>/tools/import-reader"
            VERBATIM)
    else()
        message(WARNING "Document import reader is not packaged; PDF/XLSX/DOCX imports will report the missing reader.")
    endif()
    add_custom_command(TARGET ${target_name} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E remove_directory
            "$<TARGET_FILE_DIR:${target_name}>/docs/ai"
        COMMAND ${CMAKE_COMMAND} -E make_directory
            "$<TARGET_FILE_DIR:${target_name}>/docs"
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_CURRENT_SOURCE_DIR}/docs/ai"
            "$<TARGET_FILE_DIR:${target_name}>/docs/ai"
        COMMENT "Copying release AI guide for ${target_name}"
        VERBATIM
    )
endfunction()

file(GLOB GT_SECTION_LIBRARY_FILES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/sections/*.json"
)

function(gt_copy_release_sections target_name)
    if(NOT GT_SECTION_LIBRARY_FILES)
        return()
    endif()

    add_custom_command(TARGET ${target_name} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory
            "$<TARGET_FILE_DIR:${target_name}>/sections"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${GT_SECTION_LIBRARY_FILES}
            "$<TARGET_FILE_DIR:${target_name}>/sections"
        COMMAND_EXPAND_LISTS
        COMMENT "Copying release section libraries for ${target_name}"
        VERBATIM
    )
endfunction()

add_executable(general_tensegrity_native
    src/main.cpp
    src/updates/ReleaseUpdates.cpp
    src/windows/cgcs.rc
    src/MainWindow.cpp
    src/postprocessing/MainWindowPostProcessing.cpp
    src/postprocessing/PlaybackCurve.cpp
    src/postprocessing/PlaybackCurve.h
    src/postprocessing/MainWindowPostProcessingHelpers.cpp
    src/postprocessing/MainWindowPostProcessingHelpers.h
    src/tasks/MainWindowTaskExecution.cpp
    src/tasks/MainWindowTaskExecutionHelpers.cpp
    src/tasks/MainWindowTaskExecutionHelpers.h
    src/tasks/TopologyHistoryPresentation.cpp
    src/tasks/TopologyHistoryPresentation.h
    src/modelling/MainWindowModelEditing.cpp
    src/modelling/MainWindowModelEditingHelpers.cpp
    src/modelling/MainWindowModelEditingHelpers.h
    src/modelling/PlacementSnapService.cpp
    src/modelling/PlacementSnapService.h
    src/modelling/TypedPointInput.cpp
    src/modelling/TypedPointInput.h
    src/modelling/ShapeLibraryService.cpp
    src/modelling/ShapeLibraryService.h
    src/modelling/SolidModelingKernel.cpp
    src/modelling/SolidModelingKernel.h
    src/modelling/SolidFromMesh.h
    src/modelling/TurnedSection.h
    src/geometry/GeometryBodyLink.cpp
    src/geometry/GeometryBodyLink.h
    src/geometry/GeometryInteraction.cpp
    src/geometry/GeometryInteraction.h
    src/geometry/GeometryViewLayer.cpp
    src/geometry/GeometryViewLayer.h
    src/geometry/GeometryWorkbench.cpp
    src/geometry/GeometryWorkbench.h
    src/geometry/MainWindowGeometry.cpp
    src/geometry/MainWindowTurnedPart.cpp
    src/rendering/MeshShading.cpp
    src/rendering/MeshShading.h
    src/toolbox/MainWindowToolboxTools.cpp
    src/construction/MainWindowConstructionSimulation.cpp
    src/construction/ConstructionSimulationTypes.h
    src/construction/ConstructionSimulationService.h
    src/construction/ConstructionSimulationService.cpp
    src/construction/ConstructionSimulationStorage.h
    src/construction/ConstructionSimulationStorage.cpp
    src/construction/ConstructionSimulationDialog.h
    src/construction/ConstructionSimulationDialog.cpp
    src/construction/ConstructionMemberCurveDialog.h
    src/construction/ConstructionMemberCurveDialog.cpp
    src/construction/ConstructionLoadsDialog.h
    src/construction/ConstructionLoadsDialog.cpp
    src/optimization/MainWindowStructuralOptimization.cpp
    src/optimization/StructuralOptimizationStorage.h
    src/optimization/StructuralOptimizationStorage.cpp
    src/optimization/StructuralOptimizationSettingsPanel.h
    src/optimization/StructuralOptimizationSettingsPanel.cpp
    src/optimization/StructuralOptimizationMonitorPanel.h
    src/optimization/StructuralOptimizationMonitorPanel.cpp
    src/optimization/StructuralOptimizationWindow.h
    src/optimization/StructuralOptimizationWindow.cpp
    src/construction/ConstructionStageLoads.h
    src/construction/ConstructionStageLoads.cpp
    src/construction/ConstructionPlanEditor.h
    src/construction/ConstructionPlanEditor.cpp
    src/ai/MainWindowAiChatPanel.cpp
    src/MainWindow.h
    src/SceneViewportWidget.cpp
    src/rendering/StudioRenderer.cpp
    src/rendering/StudioRenderer.h
    src/rendering/RenderSettings.h
    src/rendering/AssetAppearance.h
    src/dialogs/RenderSettingsDialog.cpp
    src/dialogs/RenderSettingsDialog.h
    src/dialogs/AssetAppearanceDialog.cpp
    src/dialogs/AssetAppearanceDialog.h
    src/postprocessing/ViewportMovie.h
    src/SceneViewportWidget.h
    src/ai/AiToolHelpers.cpp
    src/ai/AiToolHelpers.h
    src/ai/MainWindowAiPrompting.cpp
    src/ai/MainWindowAiRuntime.cpp
    src/ai/MainWindowAiViewInteraction.cpp
    src/ai/AiImportTask.cpp
    src/ai/AiImportTask.h
    src/ai/AiAgentTask.cpp
    src/ai/AiAgentTask.h
    src/ai/AiNativeTools.cpp
    src/ai/AiNativeTools.h
    src/ai/AiImageInput.cpp
    src/ai/AiImageInput.h
    src/ai/AiStatus.cpp
    src/ai/AiStatus.h
    src/ai/MainWindowAiMemory.cpp
    src/ai/MainWindowAiCache.cpp
    src/ai/MainWindowAiNetwork.cpp
    src/ai/AiToolRegistry.cpp
    src/ai/AiToolRegistry.h
    src/ai/SolidModelingAgent.cpp
    src/ai/SolidModelingAgent.h
    src/ai/SolidModelingAiTools.cpp
    src/ai/SolidModelingAiTools.h
    src/ai/StructureReadTool.cpp
    src/ai/StructureReadTool.h
    src/export/ViewportVideoExporter.cpp
    src/export/ViewportVideoExporter.h
    src/export/MembraneCuttingDxfExporter.cpp
    src/export/MembraneCuttingDxfExporter.h
    src/export/DocxBuilder.cpp
    src/export/DocxBuilder.h
    src/export/ReportChartRenderer.cpp
    src/export/ReportChartRenderer.h
    src/export/CalculationReportGenerator.cpp
    src/export/CalculationReportGenerator.h
    src/export/MainWindowCalculationReport.cpp
    src/ai/tools/MainWindowAiAnalysisTools.cpp
    src/ai/tools/AiDrives.cpp
    src/ai/tools/AiDriveChannels.cpp
    src/ai/tools/AiTurnedParts.cpp
    src/geometry/TurnedPart.h
    src/ai/tools/AiViewportRendering.h
    src/ai/tools/AiViewportRendering.inl
    src/rendering/RenderFields.h
    src/ai/tools/MainWindowAiAssets.cpp
    src/ai/tools/AiDrives.h
    src/ai/tools/AiDriveChannels.h
    src/ai/tools/AiDriveResults.inl
    src/ai/tools/AiCableJump.inl
    src/ai/tools/MainWindowAiAdvancedModelTools.cpp
    src/ai/tools/MainWindowAiAnalysisCreationTools.cpp
    src/ai/tools/AiToolSharedHelpers.cpp
    src/ai/tools/MainWindowAiCacheTools.cpp
    src/ai/tools/MainWindowAiDiagnostics.cpp
    src/ai/tools/MainWindowAiDesignWorkflowTools.cpp
    src/ai/tools/MainWindowAiGeometryTools.cpp
    src/ai/tools/MainWindowAiGuideTools.cpp
    src/ai/tools/MainWindowAiLoadTools.cpp
    src/ai/tools/MainWindowAiModelTools.cpp
    src/ai/tools/MainWindowAiOptimizationTools.cpp
    src/ai/tools/MainWindowAiConstructionTools.cpp
    src/ai/tools/MainWindowAiPostTools.cpp
    src/ai/tools/MainWindowAiProjectTools.cpp
    src/ai/tools/MainWindowAiQueryTools.cpp
    src/ai/tools/MainWindowAiRegistration.cpp
    src/ai/tools/MainWindowAiSectionTools.cpp
    src/ai/tools/MainWindowAiSelectionTools.cpp
    src/ai/tools/MainWindowAiTemplateTools.cpp
    src/ai/tools/MainWindowAiViewTools.cpp
    src/analysis/CasadiEquilibriumSystemBuilder.cpp
    src/analysis/CasadiEquilibriumSystemBuilder.h
    src/analysis/SealedGas.cpp
    src/analysis/SealedGas.h
    src/analysis/SealedGasSystem.h
    src/analysis/LowRankSystem.cpp
    src/analysis/LowRankSystem.h
    src/analysis/AnalysisTaskTypes.h
    src/analysis/DesignCodeCheck.cpp
    src/analysis/DesignCodeCheck.h
    src/analysis/DrivenSimulationService.cpp
    src/analysis/DrivenTimeHistory.cpp
    src/analysis/DrivenTimeHistory.h
    src/analysis/DriveTimePath.h
    src/analysis/CableDriveSegments.h
    src/analysis/SupportDrivePath.h
    src/analysis/DriveEquilibrium.cpp
    src/analysis/DriveEquilibrium.h
    src/analysis/DynamicInflationDrives.h
    src/analysis/PressureFrameForces.h
    src/analysis/DrivenSimulationService.h
    src/analysis/DrivenSimulationTypes.h
    src/model/JointMotor.cpp
    src/ui/JointMotorEditor.cpp
    src/analysis/CableJumpProject.cpp
    src/dialogs/JointDrivePanel.cpp
    src/dialogs/JointDrivePanel.h
    src/dialogs/JointDriveDialog.cpp
    src/dialogs/MotorLimitsDialog.cpp
    src/dialogs/MotorLimitsDialog.h
    src/dialogs/DriveSelectionDialog.cpp
    src/dialogs/DriveSelectionDialog.h
    src/dialogs/SteppedDriveAdapter.cpp
    src/dialogs/SteppedDriveAdapter.h
    src/dialogs/ActuatorSchedules.cpp
    src/dialogs/ActuatorSchedules.h
    src/dialogs/JointDriveDialog.h
    src/analysis/JointDriveTasks.cpp
    src/analysis/JointDriveTasks.h
    src/analysis/SurfaceGeometry.cpp
    src/analysis/SurfacePair.cpp
    src/analysis/DrivenContact.cpp
    src/analysis/DrivenContact.h
    src/analysis/ForceDisplacement.h
    src/analysis/ForceDisplacement.cpp
    src/dialogs/ForceDisplacementDialog.h
    src/dialogs/ForceDisplacementDialog.cpp
    src/analysis/MechanismSettings.h
    src/analysis/PulleyCable.h
    src/analysis/PulleyCableTables.h
    src/analysis/IdealJointDrive.h
    src/analysis/IdealJointSystem.h
    src/ui/JointDrivePreview.cpp
    src/ui/JointDrivePreview.h
    src/templates/MotorQuadruped.cpp
    src/templates/MotorQuadruped.h
    src/analysis/ContactLaw.h
    src/analysis/DynamicSurfaceContact.h
    src/analysis/DynamicSurfaceContact.cpp
    src/analysis/RigidContactGeometry.cpp
    src/analysis/RigidContactGeometry.h
    src/analysis/DynamicAnalysisService.cpp
    src/analysis/DynamicAnalysisService.h
    src/analysis/DynamicAnalysisTypes.h
    src/analysis/GroundMotionLibrary.cpp
    src/analysis/GroundMotionLibrary.h
    src/analysis/ForceFindingMatrixBuilder.cpp
    src/analysis/ForceFindingMatrixBuilder.h
    src/analysis/ForceFindingNullspaceSolver.cpp
    src/analysis/ForceFindingNullspaceSolver.h
    src/analysis/ForceFindingService.cpp
    src/analysis/ForceFindingService.h
    src/analysis/ForceFindingTypes.h
    src/analysis/FormFindingModelBuilder.cpp
    src/analysis/FormFindingModelBuilder.h
    src/analysis/FormFindingResultFrame.cpp
    src/analysis/FormFindingResultFrame.h
    src/analysis/FormFindingService.cpp
    src/analysis/FormFindingService.h
    src/analysis/FrictionalCasadiEquilibriumSystemBuilder.cpp
    src/analysis/FrictionalCasadiEquilibriumSystemBuilder.h
    src/analysis/StaticFrictionAnalysisService.cpp
    src/analysis/StaticFrictionAnalysisService.h
    src/analysis/FormFindingTypes.h
    src/analysis/InitialLagrangeEstimator.cpp
    src/analysis/InitialLagrangeEstimator.h
    src/analysis/LevenbergMarquardtSolver.cpp
    src/analysis/LevenbergMarquardtSolver.h
    src/analysis/LevenbergMarquardtXSolver.cpp
    src/analysis/LevenbergMarquardtXSolver.h
    src/analysis/SelfStressOptimizationService.cpp
    src/analysis/SelfStressOptimizationService.h
    src/analysis/OptimizationObjectiveUtils.h
    src/analysis/SectionOptimizationService.cpp
    src/analysis/SectionOptimizationService.h
    src/analysis/StructuralOptimizationService.cpp
    src/analysis/StructuralOptimizationService.h
    src/dialogs/OptimizationObjectiveRows.h
    src/analysis/SensitivityAnalysisService.cpp
    src/analysis/SensitivityAnalysisService.h
    src/analysis/StabilityAnalysisService.cpp
    src/analysis/StabilityAnalysisService.h
    src/analysis/ModalAnalysisService.cpp
    src/analysis/ModalAnalysisService.h
    src/analysis/GlobalStabilityAnalysisService.cpp
    src/analysis/GlobalStabilityMath.cpp
    src/analysis/GlobalStabilityAnalysisService.h
    src/analysis/ModalMassMatrixBuilder.cpp
    src/analysis/ModalMassMatrixBuilder.h
    src/analysis/TopologyCollisionService.cpp
    src/analysis/TopologyCollisionService.h
    src/analysis/TopologyFindingService.cpp
    src/analysis/TopologyFindingService.h
    src/analysis/TopologyFindingTypes.h
    src/analysis/TopologyGroundStructure.cpp
    src/analysis/TopologyGroundStructure.h
    src/analysis/TopologySymmetry.cpp
    src/analysis/TopologySymmetry.h
    src/design/ParameterDesignWorkflow.h
    src/math/LinearAlgebra.cpp
    src/math/LinearAlgebra.h
    src/math/ConstraintNullspace.cpp
    src/math/ConstraintNullspace.h
    src/math/LobpcgEigenSolver.cpp
    src/math/LobpcgEigenSolver.h
    src/math/SpectraEigenSolver.cpp
    src/math/SpectraEigenSolver.h
    src/io/ProjectFileService.cpp
    src/io/ProjectFileService.h
    src/io/LoadProgress.h
    src/io/ModelFileReader.cpp
    src/io/ModelFileReader.h
    src/io/CadGeometryImportService.cpp
    src/io/CadGeometryImportService.h
    src/io/MidasMgtFileService.cpp
    src/io/AnsysApdlExportService.cpp
    src/io/AnsysApdlFileService.cpp
    src/io/AiImportWorkflow.cpp
    src/io/AiImportExecution.cpp
    src/io/AiImportCommandTools.cpp
    src/io/AiImportProperties.cpp
    src/io/AiImportMidasPlan.cpp
    src/io/AiImportDocumentReader.cpp
    src/io/AiImportPropertyMerge.cpp
    src/io/AiImportWorkflow.h
    src/dialogs/AiImportQuestionDialog.cpp
    src/dialogs/AiImportQuestionDialog.h
    src/io/MidasMgtFileService.h
    src/io/AnsysApdlExportService.h
    src/io/AnsysApdlFileService.h
    src/io/StlMeshIO.cpp
    src/io/StlMeshIO.h
    src/io/NodeCoordinateImport.cpp
    src/io/NodeCoordinateImport.h
    src/io/TxtModelFileService.cpp
    src/io/TxtModelFileService.h
    src/managers/ConstraintCreationManager.cpp
    src/managers/ConstraintCreationManager.h
    src/managers/ElementCreationManager.cpp
    src/managers/ElementCreationManager.h
    src/managers/NodePlacementManager.cpp
    src/managers/NodePlacementManager.h
    src/managers/SubnodeEditManager.cpp
    src/managers/SubnodeEditManager.h
    src/managers/LoadCreationManager.cpp
    src/managers/LoadCreationManager.h
    src/managers/MembraneCreationManager.cpp
    src/managers/MembraneCreationManager.h
    src/model/ConstraintAlignmentService.cpp
    src/model/ConstraintAlignmentService.h
    src/model/ConstraintCandidateService.cpp
    src/model/ConstraintCandidateService.h
    src/model/ConstraintValidationService.cpp
    src/model/ConstraintValidationService.h
    src/model/DesignBaselineService.cpp
    src/model/DesignBaselineService.h
    src/analysis/MembraneMaterial.cpp
    src/analysis/MembraneMaterial.h
    src/analysis/MembraneConstitutive.h
    src/model/FormFindingResultApplier.cpp
    src/model/FormFindingResultApplier.h
    src/model/GeneralizedNodeMeshBuilder.cpp
    src/model/GeneralizedNodeMeshBuilder.h
    src/model/GuiModel.cpp
    src/model/ModelContact.cpp
    src/model/ModelContact.h
    src/model/GuiModel.h
    src/model/RealJointBuilder.cpp
    src/model/RealJointBuilder.h
    src/model/GroupingService.cpp
    src/model/GroupingService.h
    src/model/SectionGeometry.cpp
    src/model/SectionGeometry.h
    src/model/SectionLibraryService.cpp
    src/model/SectionLibraryService.h
    src/model/MembraneMesher.h
    src/model/GmshMembraneMesher.cpp
    src/model/GmshCommandMesher.cpp
    src/model/MembraneDirectionFieldService.cpp
    src/model/MembraneDirectionFieldService.h
    src/model/MembraneCuttingPatternService.cpp
    src/model/MembraneCuttingPatternService.h
    src/analysis/MembraneCutBackAnalysis.cpp
    src/analysis/MembraneCutBackAnalysis.h
    src/model/MembranePatternGeometry.cpp
    src/model/MembranePatternGeometry.h
    src/model/MembraneRefinementService.cpp
    src/model/MembraneRefinementService.h
    src/analysis/SolutionGuessTransfer.cpp
    src/analysis/SolutionGuessTransfer.h
    src/model/MembraneMeshArrangement.cpp
    src/model/MembraneMeshArrangement.h
    src/model/MembraneMeshArrangementSelfTest.cpp
    src/model/MembranePatchBuilder.cpp
    src/model/MembraneBoundaryLoopService.cpp
    src/model/MembranePatchBuilderSelfTest.cpp
    src/model/MembranePatchBuilder.h
    src/model/MembraneRemeshingService.cpp
    src/model/MembraneRemeshingService.h
    src/model/TQMeshMembraneMesher.cpp
    src/model/StlAnchorService.cpp
    src/model/StlAnchorService.h
    src/tree/ModelTreeModel.cpp
    src/tree/ModelTreeModel.h
    src/templates/CableDomeTemplateService.cpp
    src/templates/CableDomeTemplateService.h
    src/templates/CableNetTemplateService.cpp
    src/templates/CableNetTemplateService.h
    src/templates/CableTemplateEquilibrium.cpp
    src/templates/CableTemplateEquilibrium.h
    src/templates/CableTrussTemplateService.cpp
    src/templates/CableTrussTemplateService.h
    src/templates/TemplateMemberGroups.cpp
    src/templates/TemplateMemberGroups.h
    src/templates/RingTrussTemplateService.cpp
    src/templates/RingTrussTemplateService.h
    src/templates/CurveGridFrameTemplateService.cpp
    src/templates/CurveGridFrameTemplateService.h
    src/templates/GeometryKitService.cpp
    src/templates/GeometryKitService.h
    src/templates/InflatableCapsuleTemplateService.cpp
    src/templates/InflatableCapsuleTemplateService.h
    src/templates/SpaceFrameTemplateService.cpp
    src/templates/SpaceFrameTemplateService.h
    src/templates/SphericalShellTemplateService.cpp
    src/templates/SphericalShellTemplateService.h
    src/templates/StringTrussTemplateService.cpp
    src/templates/StringTrussTemplateService.h
    src/templates/TransmissionTowerTemplateService.cpp
    src/templates/TransmissionTowerTemplateService.h
    src/units/UnitSystem.cpp
    src/units/UnitSystem.h
    src/ui/ChineseLocalization.cpp
    src/ui/ChineseLocalization.h
    src/ui/UnitValueWidget.cpp
    src/ui/UnitValueWidget.h
    src/ui/CgcsIcon.cpp
    src/ui/CgcsIcon.h
    src/ui/UiScale.cpp
    src/ui/UiScale.h
    src/dialogs/ConstraintCreationDialog.cpp
    src/dialogs/ConstraintCreationDialog.h
    src/dialogs/AutoGroupDialog.cpp
    src/dialogs/AutoGroupDialog.h
    src/dialogs/BeamElementBatchEditDialog.cpp
    src/dialogs/BeamElementBatchEditDialog.h
    src/dialogs/CableDomeTemplateDialog.cpp
    src/dialogs/CableDomeTemplateDialog.h
    src/dialogs/CableNetTemplateDialog.cpp
    src/dialogs/CableNetTemplateDialog.h
    src/dialogs/CableTrussTemplateDialog.cpp
    src/dialogs/CableTrussTemplateDialog.h
    src/dialogs/RingTrussTemplateDialog.cpp
    src/dialogs/RingTrussTemplateDialog.h
    src/dialogs/StringTrussTemplateDialog.cpp
    src/dialogs/StringTrussTemplateDialog.h
    src/dialogs/TransmissionTowerTemplateDialog.cpp
    src/dialogs/TransmissionTowerTemplateDialog.h
    src/dialogs/RingBeamOptionGroup.cpp
    src/dialogs/RingBeamOptionGroup.h
    src/dialogs/CopyDialog.cpp
    src/dialogs/CopyDialog.h
    src/dialogs/CurveGridFrameTemplateDialog.cpp
    src/dialogs/CurveGridFrameTemplateDialog.h
    src/model/AxialSpring.cpp
    src/dialogs/AxialSpringDialog.cpp
    src/model/ContactFaceGeometry.cpp
    src/model/FaceSelection.cpp
    src/geometry/GuideAssemblyGeometry.cpp
    src/geometry/RollerGuide.cpp
    src/dialogs/RollerGuideDialog.cpp
    src/dialogs/ContactFaceView.cpp
    src/dialogs/ContactFaceDialog.cpp
    src/model/SurfaceMigration.cpp
    src/model/SurfaceSelection.cpp
    src/model/ContactPairPick.cpp
    src/dialogs/ContactPairPanel.cpp
    src/dialogs/ViewportContactPicker.cpp
    src/dialogs/ModelContactDialog.cpp
    src/dialogs/ModelContactDialog.h
    src/dialogs/DrivenResponseCurveDialog.cpp
    src/dialogs/DrivenResponseCurveDialog.h
    src/dialogs/NativeDriveExamples.cpp
    src/dialogs/ContactSettingsDialog.cpp
    src/dialogs/ContactSettingsDialog.h
    src/dialogs/DynamicAnalysisTaskDialog.cpp
    src/dialogs/DynamicAnalysisTaskDialog.h
    src/dialogs/DynamicResponseCurveDialog.cpp
    src/dialogs/DynamicResponseCurveDialog.h
    src/dialogs/InflatableCapsuleTemplateDialog.cpp
    src/dialogs/InflatableCapsuleTemplateDialog.h
    src/dialogs/ViewportExportDialog.cpp
    src/dialogs/ViewportExportDialog.h
    src/dialogs/CalculationReportDialog.cpp
    src/dialogs/CalculationReportDialog.h
    src/dialogs/SolveMonitorDialog.cpp
    src/dialogs/SolveMonitorDialog.h
    src/dialogs/SectionOptimizationMonitorDialog.cpp
    src/dialogs/SectionOptimizationMonitorDialog.h
    src/dialogs/SectionOptimizationTaskDialog.cpp
    src/dialogs/SectionOptimizationTaskDialog.h
    src/dialogs/RealJointOptionsWidget.cpp
    src/dialogs/RealJointOptionsWidget.h
    src/dialogs/SectionSelectionDialog.cpp
    src/dialogs/SectionSelectionDialog.h
    src/dialogs/SpaceFrameTemplateDialog.cpp
    src/dialogs/SpaceFrameTemplateDialog.h
    src/dialogs/SphericalShellTemplateDialog.cpp
    src/dialogs/SphericalShellTemplateDialog.h
    src/dialogs/ElementCreationDialog.cpp
    src/dialogs/ElementCreationDialog.h
    src/dialogs/MembraneCuttingPatternDialog.cpp
    src/dialogs/MembraneCuttingPatternDialog.h
    src/dialogs/MembranePatternPreviewLayout.cpp
    src/dialogs/MembranePatternPreviewLayout.h
    src/dialogs/MembraneCutBackDialog.cpp
    src/dialogs/MembraneCutBackDialog.h
    src/dialogs/MembraneElementDialog.cpp
    src/dialogs/MembraneElementDialog.h
    src/dialogs/GeneralizedNodeEditDialog.cpp
    src/dialogs/GeneralizedNodeEditDialog.h
    src/dialogs/GradientAnalysisDialog.cpp
    src/dialogs/GradientAnalysisDialog.h
    src/dialogs/LoadCreationDialog.cpp
    src/dialogs/LoadCreationDialog.h
    src/dialogs/NodeCreationDialog.cpp
    src/dialogs/NodeCreationDialog.h
    src/dialogs/NodeImportDialog.cpp
    src/dialogs/NodeImportDialog.h
    src/dialogs/SubnodeEditorDialog.cpp
    src/dialogs/SubnodeEditorDialog.h
    src/dialogs/ForceFindingTaskDialog.cpp
    src/dialogs/ForceFindingTaskDialog.h
    src/dialogs/ForceOptimizationDialog.cpp
    src/dialogs/ForceOptimizationDialog.h
    src/dialogs/ParameterDesignTaskDialog.cpp
    src/dialogs/ParameterDesignTaskDialog.h
    src/dialogs/StaticAnalysisTaskDialog.cpp
    src/dialogs/StaticAnalysisTaskDialog.h
    src/dialogs/ModalAnalysisTaskDialog.cpp
    src/dialogs/ModalAnalysisTaskDialog.h
    src/dialogs/GlobalStabilityWindow.cpp
    src/dialogs/GlobalStabilityWindow.h
    src/dialogs/StabilityTaskDialog.cpp
    src/dialogs/StabilityTaskDialog.h
    src/dialogs/TopologyFindingTaskDialog.cpp
    src/dialogs/TopologyFindingTaskDialog.h
    src/dialogs/StlAnchorImportDialog.cpp
    src/dialogs/StlAnchorImportDialog.h
    src/dialogs/SubnodeEditDialog.cpp
    src/dialogs/SubnodeEditDialog.h
    resources.qrc
)

# Ninja takes header dependencies from cl /showIncludes and matches its
# "Note: including file:" prefix byte for byte. The Chinese compiler prints it
# in the console code page (GBK under 936, UTF-8 under 65001), so a prefix
# written by one terminal never matches builds started from another and ninja
# records no dependencies. With the English language pack installed, cl runs
# with VSLANG=1033 and the prefix is plain ASCII. Without it, every source
# depends on every header: correct, but any header edit rebuilds everything.
set(GT_HEADER_DEPENDS_FALLBACK OFF)
if(MSVC AND CMAKE_GENERATOR MATCHES "Ninja")
    set(GT_HEADER_DEPENDS_FALLBACK ON)
    set(_gt_showincludes_dir "${CMAKE_BINARY_DIR}/CMakeFiles/gt_showincludes")
    file(WRITE "${_gt_showincludes_dir}/gt_probe.h" "")
    file(WRITE "${_gt_showincludes_dir}/gt_probe.cpp" "#include \"gt_probe.h\"\n")
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E env VSLANG=1033
            "${CMAKE_CXX_COMPILER}" /nologo /showIncludes /Zs gt_probe.cpp
        WORKING_DIRECTORY "${_gt_showincludes_dir}"
        OUTPUT_VARIABLE _gt_showincludes_out
        ERROR_VARIABLE _gt_showincludes_out
        RESULT_VARIABLE _gt_showincludes_result
        ENCODING NONE
    )
    if(_gt_showincludes_result EQUAL 0
            AND _gt_showincludes_out MATCHES "(^|\n)(Note: including file:[ \t]+)[A-Za-z]:[^\n]*gt_probe\\.h")
        set(CMAKE_CL_SHOWINCLUDES_PREFIX "${CMAKE_MATCH_2}")
        set(CMAKE_CXX_CL_SHOWINCLUDES_PREFIX "${CMAKE_MATCH_2}")
        set_target_properties(general_tensegrity_native PROPERTIES
            CXX_COMPILER_LAUNCHER "${CMAKE_COMMAND};-E;env;VSLANG=1033"
        )
        set(GT_HEADER_DEPENDS_FALLBACK OFF)
    else()
        message(STATUS "cl /showIncludes is localized; install the Visual Studio English "
            "language pack so header edits rebuild only the sources that include them.")
    endif()
endif()

if(GT_HEADER_DEPENDS_FALLBACK)
    set_source_files_properties(${GT_PROJECT_CPP_SOURCES}
        PROPERTIES OBJECT_DEPENDS "${GT_PROJECT_PUBLIC_HEADERS}"
    )
endif()

set_target_properties(general_tensegrity_native PROPERTIES OUTPUT_NAME cgcs)

# Compile the editable Qt Linguist catalog and embed it in the executable.
find_program(CGCS_LRELEASE NAMES lrelease HINTS "${Qt6_DIR}/../../../bin" REQUIRED)
set(cgcs_catalog "${CMAKE_CURRENT_SOURCE_DIR}/translations/cgcs_en.ts")
set(cgcs_qm "${CMAKE_CURRENT_BINARY_DIR}/cgcs_en.qm")
add_custom_command(OUTPUT "${cgcs_qm}"
    COMMAND "${CGCS_LRELEASE}" -silent -nounfinished "${cgcs_catalog}" -qm "${cgcs_qm}"
    DEPENDS "${cgcs_catalog}" VERBATIM)
set_source_files_properties("${cgcs_qm}" PROPERTIES GENERATED TRUE QT_RESOURCE_ALIAS "cgcs_en.qm")
qt_add_resources(general_tensegrity_native cgcs_i18n PREFIX "/i18n" FILES "${cgcs_qm}")


if(MSVC)
    set_source_files_properties(
        src/model/GuiModel.cpp
        src/model/ModelContact.cpp
        src/model/GroupingService.cpp
        src/io/ProjectFileService.cpp
        src/analysis/FormFindingModelBuilder.cpp
        src/analysis/ForceFindingMatrixBuilder.cpp
        src/analysis/ForceFindingNullspaceSolver.cpp
        src/analysis/ForceFindingService.cpp
        src/analysis/SelfStressOptimizationService.cpp
        src/model/TQMeshMembraneMesher.cpp
        PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Release>:/Od>"
    )
endif()

target_include_directories(general_tensegrity_native PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/third_party
    ${GT_CASADI_INCLUDE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/external/tqmesh_src/TQMesh-1.4.0/src/algorithm
    ${CMAKE_CURRENT_SOURCE_DIR}/external/tqmesh_src/TQMesh-1.4.0/src/utils
)

target_compile_definitions(general_tensegrity_native PRIVATE
    UNICODE
    _UNICODE
    _USE_MATH_DEFINES
)

if(MSVC)
    target_compile_options(general_tensegrity_native PRIVATE /utf-8 /bigobj)
endif()

if(CGCS_USE_GMSH_DLL)
    target_compile_definitions(general_tensegrity_native PRIVATE CGCS_ENABLE_GMSH)
endif()

if(GT_OPENCASCADE_TARGETS)
    target_compile_definitions(general_tensegrity_native PRIVATE GT_HAS_OPENCASCADE)
    target_link_directories(general_tensegrity_native PRIVATE "${OpenCASCADE_LIBRARY_DIR}")
endif()

if(highs_FOUND)
    target_compile_definitions(general_tensegrity_native PRIVATE GT_HAS_HIGHS)
endif()

target_link_libraries(general_tensegrity_native PRIVATE
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
    Qt6::Network
    Qt6::Xml
    fcl
    gt_math_backend
    Spectra::Spectra
    "${GT_CASADI_LIB_DIR}/casadi.lib"
    opengl32
)

if(WIN32)
    target_link_libraries(general_tensegrity_native PRIVATE
        mfplat
        mf
        mfreadwrite
        mfuuid
    )
endif()

if(GT_OPENCASCADE_TARGETS)
    target_link_libraries(general_tensegrity_native PRIVATE ${GT_OPENCASCADE_TARGETS})
endif()

if(highs_FOUND)
    target_link_libraries(general_tensegrity_native PRIVATE highs::highs)
endif()

gt_copy_runtime_dlls(general_tensegrity_native)
gt_copy_release_docs(general_tensegrity_native)
gt_copy_release_sections(general_tensegrity_native)
gt_deploy_qt_runtime(general_tensegrity_native)

add_custom_command(TARGET general_tensegrity_native POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/examples" "$<TARGET_FILE_DIR:general_tensegrity_native>/examples"
    COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/docs/images" "$<TARGET_FILE_DIR:general_tensegrity_native>/docs/images"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_CURRENT_SOURCE_DIR}/START.html" "$<TARGET_FILE_DIR:general_tensegrity_native>/START.html"
    VERBATIM)

# Editable projects for the standard structural dynamics solver.
set(CGCS_ROBOT_FILES Jump.cgcs Motor-cable.cgcs Backflip.cgcs)
list(TRANSFORM CGCS_ROBOT_FILES PREPEND "${CMAKE_CURRENT_SOURCE_DIR}/tools/robotics/")
add_custom_target(cgcs_robot_files
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:general_tensegrity_native>/tools/robotics"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${CGCS_ROBOT_FILES}
        "$<TARGET_FILE_DIR:general_tensegrity_native>/tools/robotics"
    VERBATIM)
add_dependencies(general_tensegrity_native cgcs_robot_files)
