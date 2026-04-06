cmake_minimum_required(VERSION 3.21)
project(VSAT_Next LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(VSAT_BUILD_QT "Build Qt viewer if Qt is available" OFF)
option(VSAT_BUILD_TESTS "Build smoke tests" ON)

set(VSAT_CORE_SOURCES
    src/core/preprocessor.cpp
    src/core/carrier_detector.cpp
    src/core/parameter_estimator.cpp
    src/core/modulation_feature_extractor.cpp
    src/core/iq_synchronizer.cpp
    src/core/iq_file_io.cpp
    src/core/frame_synchronizer.cpp
    src/core/frame_parser.cpp
    src/core/final_decoder.cpp
    src/core/plugin_runtime.cpp
    src/core/scan_tracker.cpp
    src/core/gnss_navigation_solver.cpp
    src/core/constellation_feature_extractor.cpp
    src/core/modulation_classifier.cpp
    src/core/demodulator.cpp
    src/core/emitter_identifier.cpp
    src/core/protocol_parser.cpp
    src/core/result_sorter.cpp
    src/core/signal_catalog.cpp
    src/core/pipeline.cpp
    src/core/synthetic_signal.cpp
)

add_library(vsat_core STATIC ${VSAT_CORE_SOURCES})
target_include_directories(vsat_core PUBLIC include)

add_executable(vsat_cli src/app/main.cpp)
target_link_libraries(vsat_cli PRIVATE vsat_core)

if(VSAT_BUILD_TESTS)
    add_executable(vsat_smoke_test tests/smoke_test.cpp)
    target_link_libraries(vsat_smoke_test PRIVATE vsat_core)
endif()

if(VSAT_BUILD_QT)
    find_package(Qt6 COMPONENTS Widgets QUIET)
    if(Qt6_FOUND)
        qt_standard_project_setup()
        qt_add_executable(vsat_qt_viewer
            apps/qt_viewer/main.cpp
            apps/qt_viewer/main_window.cpp
            apps/qt_viewer/main_window.h
        )
        target_link_libraries(vsat_qt_viewer PRIVATE vsat_core Qt6::Widgets)
        target_include_directories(vsat_qt_viewer PRIVATE include)
    endif()
endif()
