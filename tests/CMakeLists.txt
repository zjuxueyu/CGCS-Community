cmake_minimum_required(VERSION 3.20)
project(ai_import_workflow_tests LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(IMPORT_SUPPORT ../src/io/AiImportExecution.cpp ../src/io/AiImportProperties.cpp ../src/io/AiImportMidasPlan.cpp ../src/io/AiImportDocumentReader.cpp)
list(APPEND IMPORT_SUPPORT ../src/io/AiImportPropertyMerge.cpp)
list(APPEND IMPORT_SUPPORT ../src/io/AiImportCommandTools.cpp)
find_package(Qt6 REQUIRED COMPONENTS Core Widgets Network Test)
add_executable(ai_import_workflow_tests
    AiImportWorkflowTests.cpp
    ../src/io/AiImportWorkflow.cpp
    ../src/dialogs/AiImportQuestionDialog.cpp)
target_include_directories(ai_import_workflow_tests PRIVATE ../src)
target_link_libraries(ai_import_workflow_tests PRIVATE Qt6::Core Qt6::Widgets)
if(MSVC)
    target_compile_options(ai_import_workflow_tests PRIVATE /utf-8 /W4)
endif()
enable_testing()
add_executable(ai_activity_button_tests AiActivityButtonTests.cpp ../src/ui/CgcsIcon.cpp)
target_include_directories(ai_activity_button_tests PRIVATE ../src)
target_link_libraries(ai_activity_button_tests PRIVATE Qt6::Widgets Qt6::Test)
if(MSVC)
    target_compile_options(ai_activity_button_tests PRIVATE /utf-8)
endif()
add_test(NAME ai_activity_button COMMAND ai_activity_button_tests)
set_tests_properties(ai_activity_button PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")

add_executable(real_joint_builder_tests RealJointBuilderTests.cpp
    ../src/model/RealJointBuilder.cpp ../src/model/GuiModel.cpp ../src/model/SectionGeometry.cpp
    ../src/model/GeneralizedNodeMeshBuilder.cpp ../src/analysis/MembraneMaterial.cpp
    ../src/model/ConstraintValidationService.cpp ../src/io/ProjectFileService.cpp
    ../src/analysis/FormFindingResultFrame.cpp ../src/model/FormFindingResultApplier.cpp
    ../src/math/LinearAlgebra.cpp ../src/analysis/FormFindingModelBuilder.cpp
    ../src/dialogs/RealJointOptionsWidget.cpp ../src/ui/UnitValueWidget.cpp ../src/units/UnitSystem.cpp)
set_target_properties(real_joint_builder_tests PROPERTIES AUTOMOC ON)
target_include_directories(real_joint_builder_tests PRIVATE ../src ../external/include/eigen3)
target_link_libraries(real_joint_builder_tests PRIVATE Qt6::Core Qt6::Gui Qt6::Widgets)
if(MSVC)
    target_compile_options(real_joint_builder_tests PRIVATE /utf-8 /bigobj /Od /Gy)
    target_link_options(real_joint_builder_tests PRIVATE /OPT:REF)
else()
    target_compile_options(real_joint_builder_tests PRIVATE -ffunction-sections -fdata-sections)
    if(APPLE)
        target_link_options(real_joint_builder_tests PRIVATE -Wl,-dead_strip)
    else()
        target_link_options(real_joint_builder_tests PRIVATE -Wl,--gc-sections)
    endif()
endif()
file(GLOB_RECURSE REAL_JOINT_TEST_HEADERS CONFIGURE_DEPENDS ../src/model/*.h ../src/math/*.h ../src/analysis/Membrane*.h)
get_target_property(REAL_JOINT_TEST_SOURCES real_joint_builder_tests SOURCES)
set_source_files_properties(${REAL_JOINT_TEST_SOURCES} PROPERTIES OBJECT_DEPENDS "${REAL_JOINT_TEST_HEADERS}")
add_test(NAME real_joint_builder COMMAND real_joint_builder_tests)
set_tests_properties(real_joint_builder PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
add_executable(membrane_boundary_loop_tests MembraneBoundaryLoopTests.cpp
    ../src/model/MembraneBoundaryLoopService.cpp)
target_include_directories(membrane_boundary_loop_tests PRIVATE ../src)
if(MSVC)
    target_compile_options(membrane_boundary_loop_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME membrane_boundary_loops COMMAND membrane_boundary_loop_tests)
add_executable(section_geometry_tests SectionGeometryTests.cpp
    ../src/model/SectionGeometry.cpp ../src/model/SectionLibraryService.cpp)
target_include_directories(section_geometry_tests PRIVATE ../src)
target_link_libraries(section_geometry_tests PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(section_geometry_tests PRIVATE /utf-8 /W4)
endif()
add_custom_command(TARGET section_geometry_tests POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/../sections" "$<TARGET_FILE_DIR:section_geometry_tests>/sections"
    VERBATIM)
add_test(NAME section_geometry COMMAND section_geometry_tests)
add_executable(ai_import_command_tests AiImportCommandTests.cpp ../src/io/AiImportWorkflow.cpp ${IMPORT_SUPPORT})
target_include_directories(ai_import_command_tests PRIVATE ../src)
target_link_libraries(ai_import_command_tests PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(ai_import_command_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME ai_import_commands COMMAND ai_import_command_tests)
add_executable(ai_import_execution_tests AiImportExecutionTests.cpp ../src/io/AiImportWorkflow.cpp ${IMPORT_SUPPORT})
target_include_directories(ai_import_execution_tests PRIVATE ../src)
target_link_libraries(ai_import_execution_tests PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(ai_import_execution_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME ai_import_execution COMMAND ai_import_execution_tests)
add_test(NAME ai_import_workflow COMMAND ai_import_workflow_tests)
set_tests_properties(ai_import_workflow PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")

add_executable(ai_status_tests AiStatusTests.cpp
    ../src/ai/AiStatus.cpp ../src/ai/MainWindowAiNetwork.cpp ../src/ai/AiAgentTask.cpp
    ../src/ai/AiNativeTools.cpp)
target_include_directories(ai_status_tests PRIVATE network_stub ../src)
target_link_libraries(ai_status_tests PRIVATE Qt6::Widgets Qt6::Network Qt6::Test)
if(MSVC)
    target_compile_options(ai_status_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME ai_status COMMAND ai_status_tests)
set_tests_properties(ai_status PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")

add_executable(ai_agent_task_tests AiAgentTaskTests.cpp ../src/ai/AiAgentTask.cpp)
target_include_directories(ai_agent_task_tests PRIVATE ../src)
target_link_libraries(ai_agent_task_tests PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(ai_agent_task_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME ai_agent_task COMMAND ai_agent_task_tests)

add_executable(ai_native_tools_tests AiNativeToolsTests.cpp ../src/ai/AiNativeTools.cpp ../src/ai/AiToolRegistry.cpp)
target_include_directories(ai_native_tools_tests PRIVATE ../src)
target_link_libraries(ai_native_tools_tests PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(ai_native_tools_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME ai_native_tools COMMAND ai_native_tools_tests)

add_executable(ai_import_task_tests AiImportTaskTests.cpp
    ../src/ai/AiImportTask.cpp ../src/io/AiImportWorkflow.cpp)
target_include_directories(ai_import_task_tests PRIVATE ../src)
target_link_libraries(ai_import_task_tests PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(ai_import_task_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME ai_import_completion COMMAND ai_import_task_tests)

add_executable(ai_import_local_tools_tests AiImportLocalToolsTests.cpp
    ../src/ai/AiImportTask.cpp ../src/io/AiImportWorkflow.cpp)
target_include_directories(ai_import_local_tools_tests PRIVATE ../src)
target_link_libraries(ai_import_local_tools_tests PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(ai_import_local_tools_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME ai_import_local_tools COMMAND ai_import_local_tools_tests)

add_executable(ai_import_material_tests AiImportGeometryFirstTests.cpp
    ../src/ai/AiImportTask.cpp ../src/io/AiImportWorkflow.cpp)
target_include_directories(ai_import_material_tests PRIVATE ../src)
target_link_libraries(ai_import_material_tests PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(ai_import_material_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME ai_import_materials COMMAND ai_import_material_tests)

add_executable(ai_import_unit_context_tests AiImportUnitContextTests.cpp ../src/io/AiImportWorkflow.cpp)
target_include_directories(ai_import_unit_context_tests PRIVATE ../src)
target_link_libraries(ai_import_unit_context_tests PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(ai_import_unit_context_tests PRIVATE /utf-8 /W4)
endif()
add_test(NAME ai_import_unit_context COMMAND ai_import_unit_context_tests)
foreach(target ai_import_workflow_tests ai_import_task_tests ai_import_local_tools_tests ai_import_material_tests ai_import_unit_context_tests)
    target_sources(${target} PRIVATE ${IMPORT_SUPPORT})
endforeach()

# Some localized MSVC installations emit /showIncludes in a code page that
# Ninja cannot decode. Track the small shared import header set explicitly so
# a class layout change cannot link old test objects against a new workflow.
file(GLOB IMPORT_TEST_HEADERS CONFIGURE_DEPENDS ../src/io/AiImport*.h ../src/ai/AiImportTask.h ../src/ai/AiStatus.h)
foreach(target ai_import_command_tests ai_import_execution_tests ai_import_workflow_tests ai_import_task_tests ai_import_local_tools_tests ai_import_material_tests ai_import_unit_context_tests ai_status_tests)
    get_target_property(test_sources ${target} SOURCES)
    foreach(source IN LISTS test_sources)
        set_property(SOURCE ${source} APPEND PROPERTY OBJECT_DEPENDS ${IMPORT_TEST_HEADERS})
    endforeach()
endforeach()

# Pattern geometry and its public types are shared by the DXF and service suites.
add_library(membrane_cutting_test_geometry STATIC ../src/model/MembranePatternGeometry.cpp)
target_include_directories(membrane_cutting_test_geometry PUBLIC ../src)
target_link_libraries(membrane_cutting_test_geometry PUBLIC Qt6::Core Qt6::Gui)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../external/include/eigen3/Eigen/Core")
    target_include_directories(membrane_cutting_test_geometry PUBLIC ../external/include/eigen3)
else()
    find_package(Eigen3 CONFIG QUIET HINTS
        "${CMAKE_CURRENT_SOURCE_DIR}/../build/Release/vcpkg_installed/x64-windows/share/eigen3")
    if(TARGET Eigen3::Eigen)
        target_link_libraries(membrane_cutting_test_geometry PUBLIC Eigen3::Eigen)
    endif()
endif()
if(MSVC)
    target_compile_options(membrane_cutting_test_geometry PUBLIC /utf-8 /bigobj)
endif()

add_executable(membrane_cutting_dxf_export_tests MembraneCuttingDxfExportTests.cpp
    ../src/export/MembraneCuttingDxfExporter.cpp)
target_link_libraries(membrane_cutting_dxf_export_tests PRIVATE membrane_cutting_test_geometry)
if(MSVC)
    target_compile_options(membrane_cutting_dxf_export_tests PRIVATE /W4)
endif()
add_test(NAME membrane_cutting_dxf_export COMMAND membrane_cutting_dxf_export_tests)

add_executable(membrane_pattern_preview_layout_tests MembranePatternPreviewLayoutTests.cpp
    ../src/dialogs/MembranePatternPreviewLayout.cpp)
target_link_libraries(membrane_pattern_preview_layout_tests PRIVATE membrane_cutting_test_geometry)
add_test(NAME membrane_pattern_preview_layout COMMAND membrane_pattern_preview_layout_tests)

# The three service suites use the same mesher, material model and template fixtures.
add_library(membrane_cutting_test_support STATIC
    ../src/model/MembraneCuttingPatternService.cpp ../src/model/MembraneMeshArrangement.cpp
    ../src/model/GuiModel.cpp
    ../src/model/DesignBaselineService.cpp ../src/model/GroupingService.cpp ../src/model/JointMotor.cpp
    ../src/model/GeneralizedNodeMeshBuilder.cpp ../src/analysis/MembraneMaterial.cpp
    ../src/math/LinearAlgebra.cpp ../src/templates/InflatableCapsuleTemplateService.cpp
    ../src/templates/TemplateMemberGroups.cpp)
target_include_directories(membrane_cutting_test_support PRIVATE ../external/include)
target_link_libraries(membrane_cutting_test_support PUBLIC membrane_cutting_test_geometry)
function(add_membrane_cutting_test name source)
    add_executable(${name}_tests ${source})
    target_link_libraries(${name}_tests PRIVATE membrane_cutting_test_support)
    add_test(NAME ${name} COMMAND ${name}_tests)
    set_tests_properties(${name} PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
endfunction()
add_membrane_cutting_test(membrane_cutting_pattern_service MembraneCuttingPatternServiceTests.cpp)
add_membrane_cutting_test(membrane_cutting_partition MembraneCuttingPartitionTests.cpp)
add_membrane_cutting_test(membrane_cut_back MembraneCutBackTests.cpp)

add_executable(inflatable_capsule_template_tests InflatableCapsuleTemplateTests.cpp
    ../src/model/GuiModel.cpp ../src/model/GeneralizedNodeMeshBuilder.cpp
    ../src/analysis/MembraneMaterial.cpp ../src/math/LinearAlgebra.cpp
    ../src/templates/InflatableCapsuleTemplateService.cpp)
target_include_directories(inflatable_capsule_template_tests PRIVATE ../src ../external/include/eigen3 ../external/include)
target_link_libraries(inflatable_capsule_template_tests PRIVATE Qt6::Core Qt6::Gui)
if(MSVC)
    target_compile_options(inflatable_capsule_template_tests PRIVATE /utf-8 /bigobj)
endif()
add_test(NAME inflatable_capsule_template COMMAND inflatable_capsule_template_tests)

add_executable(membrane_refinement_service_tests MembraneRefinementServiceTests.cpp
    ../src/model/MembraneRefinementService.cpp ../src/model/GuiModel.cpp
    ../src/model/GeneralizedNodeMeshBuilder.cpp ../src/analysis/MembraneMaterial.cpp
    ../src/math/LinearAlgebra.cpp)
target_include_directories(membrane_refinement_service_tests PRIVATE ../src ../external/include/eigen3)
target_link_libraries(membrane_refinement_service_tests PRIVATE Qt6::Core Qt6::Gui)
if(MSVC)
    target_compile_options(membrane_refinement_service_tests PRIVATE /utf-8 /bigobj)
endif()
add_test(NAME membrane_refinement_service COMMAND membrane_refinement_service_tests)

# 整体稳定系数数学部分（屈曲特征问题 / 刚度惯性 / 荷载系数搜索），只需 Eigen + Spectra。
find_package(Eigen3 CONFIG QUIET)
find_package(spectra CONFIG QUIET)
if(TARGET Eigen3::Eigen AND TARGET Spectra::Spectra)
    add_executable(global_stability_math_tests GlobalStabilityMathTests.cpp
        ../src/analysis/GlobalStabilityMath.cpp)
    target_include_directories(global_stability_math_tests PRIVATE ../src)
    target_link_libraries(global_stability_math_tests PRIVATE Qt6::Core Qt6::Widgets Eigen3::Eigen Spectra::Spectra)
    if(MSVC)
        target_compile_options(global_stability_math_tests PRIVATE /utf-8 /bigobj)
    endif()
    add_test(NAME global_stability_math COMMAND global_stability_math_tests)
else()
    message(STATUS "Eigen3/spectra not found: global_stability_math_tests skipped")
endif()
