cmake_minimum_required(VERSION 3.24)
project(PathRefine VERSION 0.257 LANGUAGES CXX)

if(NOT WIN32 AND NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "PathRefine supports Windows and Linux.")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
if(WIN32)
    set(CMAKE_INSTALL_BINDIR ".")
else()
    include(GNUInstallDirs)
endif()

find_package(Qt6 6.8 REQUIRED COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets Svg Concurrent)
qt_standard_project_setup()

add_library(pathrefine_compute STATIC
    src/compute/corner_detection.cpp
    src/compute/corner_rounding.cpp
    src/compute/noise_smoothing.cpp
    src/compute/spline_sampling.cpp
    src/compute/adaptive_resampling.cpp
    src/compute/collinear_filter.cpp
)
target_include_directories(pathrefine_compute PUBLIC src)
target_link_libraries(pathrefine_compute PRIVATE Qt6::Core)
if(MSVC)
    target_compile_options(pathrefine_compute PRIVATE /W4 /fp:strict)
else()
    target_compile_options(pathrefine_compute PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)
endif()

add_library(pathrefine_core STATIC
    src/core/toolpath.cpp
    src/core/curvature_comb.cpp
    src/core/path_deviation.cpp
    src/core/config.cpp
    src/core/filter_pipeline.cpp
    src/core/selection.cpp
    src/core/document.cpp
    src/io/gcode.cpp
    src/io/gcode_profile.cpp
    src/io/profile_store.cpp
    src/io/gcode_writer.cpp
)
target_include_directories(pathrefine_core PUBLIC src)
target_link_libraries(pathrefine_core PUBLIC pathrefine_compute Qt6::Core PRIVATE Qt6::Concurrent)
if(MSVC)
    target_compile_options(pathrefine_core PRIVATE /W4)
else()
    target_compile_options(pathrefine_core PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)
endif()

add_library(pathrefine_gui STATIC
    src/gui/camera.cpp
    src/gui/scene.cpp
    src/gui/deviation_mesh.cpp
    src/gui/gl_view.cpp
    src/gui/swap_interval.cpp
    src/gui/filter_editor.cpp
    src/gui/origin_picker.cpp
    src/gui/theme.cpp
    src/gui/title_bar.cpp
    src/gui/inspector.cpp
    src/gui/main_window.cpp
    src/gui/controller.cpp
    src/gui/gcode_configurator.cpp
)
target_link_libraries(pathrefine_gui PUBLIC pathrefine_core Qt6::Gui Qt6::Widgets Qt6::OpenGL Qt6::OpenGLWidgets Qt6::Svg Qt6::Concurrent)
if(NOT MSVC)
    target_compile_options(pathrefine_gui PRIVATE -Wall -Wextra -Wpedantic)
endif()
qt_add_resources(pathrefine_gui icons
    PREFIX "/icons"
    BASE "resources/icons"
    FILES resources/icons/pathrefine.ico
        resources/icons/workpiece.svg
        resources/icons/chevron-down.svg
        resources/icons/checkmark.svg
)
qt_add_executable(pathrefine WIN32 src/main.cpp)
target_link_libraries(pathrefine PRIVATE pathrefine_gui)
target_compile_definitions(pathrefine PRIVATE PATHREFINE_VERSION="${PROJECT_VERSION}")
if(WIN32)
    configure_file(resources/pathrefine.rc.in ${CMAKE_CURRENT_BINARY_DIR}/pathrefine.rc @ONLY)
    target_sources(pathrefine PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/pathrefine.rc)
endif()
file(GENERATE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/pathrefine-version.txt CONTENT "${PROJECT_VERSION}\n")

install(TARGETS pathrefine RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
file(GLOB profile_templates CONFIGURE_DEPENDS "resources/profile-templates/*.prp")
foreach(profile IN LISTS profile_templates)
    get_filename_component(filename "${profile}" NAME)
    configure_file("${profile}" "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/profile-templates/${filename}" COPYONLY)
endforeach()
install(DIRECTORY resources/profile-templates DESTINATION "${CMAKE_INSTALL_BINDIR}" FILES_MATCHING PATTERN "*.prp")
option(PATHREFINE_APPIMAGE "Build for the portable Linux AppImage layout" OFF)
if(PATHREFINE_APPIMAGE)
    target_compile_definitions(pathrefine PRIVATE PATHREFINE_APPIMAGE)
endif()
if(WIN32)
    install(FILES LICENSE README.md DESTINATION "${CMAKE_INSTALL_BINDIR}")
    qt_generate_deploy_app_script(TARGET pathrefine OUTPUT_SCRIPT deploy_script
        NO_TRANSLATIONS DEPLOY_TOOL_OPTIONS
            --no-system-dxc-compiler
            --include-plugins qsvg,qsvgicon
            --skip-plugin-types generic,networkinformation,tls
            --exclude-plugins qgif,qjpeg)
    install(SCRIPT ${deploy_script})
    get_target_property(qt_core_dll Qt6::Core IMPORTED_LOCATION_RELEASE)
    get_filename_component(PATHREFINE_QT_BIN "${qt_core_dll}" DIRECTORY)
    configure_file(cmake/DeployWindowsDependencies.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/DeployWindowsDependencies.cmake @ONLY)
    install(SCRIPT ${CMAKE_CURRENT_BINARY_DIR}/DeployWindowsDependencies.cmake)
else()
    install(FILES LICENSE README.md DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/${PROJECT_NAME}")
    install(FILES resources/pathrefine.desktop DESTINATION ${CMAKE_INSTALL_DATADIR}/applications)
    install(FILES resources/icons/pathrefine.png DESTINATION ${CMAKE_INSTALL_DATADIR}/icons/hicolor/256x256/apps)
endif()

qt_add_executable(pathrefine-validate EXCLUDE_FROM_ALL src/tools/validate.cpp)
target_link_libraries(pathrefine-validate PRIVATE pathrefine_core)

include(CTest)
if(BUILD_TESTING)
    find_package(Qt6 REQUIRED COMPONENTS Test)
    qt_add_executable(corner_rounding_test tests/corner_rounding_test.cpp)
    target_link_libraries(corner_rounding_test PRIVATE pathrefine_core Qt6::Test)
    add_test(NAME corner_rounding_test COMMAND corner_rounding_test)

    qt_add_executable(noise_smoothing_test tests/noise_smoothing_test.cpp)
    target_link_libraries(noise_smoothing_test PRIVATE pathrefine_compute Qt6::Test)
    add_test(NAME noise_smoothing_test COMMAND noise_smoothing_test)

    qt_add_executable(config_test tests/config_test.cpp)
    target_link_libraries(config_test PRIVATE pathrefine_core Qt6::Test)
    add_test(NAME config_test COMMAND config_test)

    qt_add_executable(main_window_test tests/main_window_test.cpp)
    target_link_libraries(main_window_test PRIVATE pathrefine_gui Qt6::Test)
    add_test(NAME main_window_test COMMAND main_window_test -platform offscreen)
endif()
