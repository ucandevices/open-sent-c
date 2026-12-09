# Based on cmake/ExternalAnalyzerSDK.cmake from saleae/SampleAnalyzer
# (MIT License, Copyright (c) 2021 Saleae).
#
# Fetches the Saleae Analyzer SDK at configure time.  To build offline, point
# FETCHCONTENT_SOURCE_DIR_ANALYZERSDK at a local clone of
# https://github.com/saleae/AnalyzerSDK.
include(FetchContent)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED YES)

if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY OR NOT CMAKE_LIBRARY_OUTPUT_DIRECTORY)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin/)
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin/)
endif()

if(NOT TARGET Saleae::AnalyzerSDK)
    FetchContent_Declare(
        analyzersdk
        GIT_REPOSITORY https://github.com/saleae/AnalyzerSDK.git
        GIT_TAG        e3c4b4ffda1c162c024a5913520aed17c6edb238
    )
    FetchContent_GetProperties(analyzersdk)
    if(NOT analyzersdk_POPULATED)
        # The SDK has no CMakeLists.txt: populate only, then load its config.
        FetchContent_MakeAvailable(analyzersdk)
    endif()
    include(${analyzersdk_SOURCE_DIR}/AnalyzerSDKConfig.cmake)

    if(APPLE OR WIN32)
        get_target_property(analyzersdk_lib_location Saleae::AnalyzerSDK IMPORTED_LOCATION)
        file(COPY ${analyzersdk_lib_location} DESTINATION ${CMAKE_LIBRARY_OUTPUT_DIRECTORY})
    endif()
endif()

function(add_analyzer_plugin TARGET)
    set(options)
    set(single_value_args)
    set(multi_value_args SOURCES)
    cmake_parse_arguments(_p "${options}" "${single_value_args}" "${multi_value_args}" ${ARGN})

    add_library(${TARGET} MODULE ${_p_SOURCES})
    target_link_libraries(${TARGET} PRIVATE Saleae::AnalyzerSDK)

    set(ANALYZER_DESTINATION "Analyzers")
    install(TARGETS ${TARGET} RUNTIME DESTINATION ${ANALYZER_DESTINATION}
                              LIBRARY DESTINATION ${ANALYZER_DESTINATION})

    # Logic loads every analyzer in the folder it is pointed at, so the
    # plugin gets a folder of its own (also for multi-config generators).
    set_target_properties(${TARGET} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY $<1:${CMAKE_BINARY_DIR}/${ANALYZER_DESTINATION}>
        LIBRARY_OUTPUT_DIRECTORY $<1:${CMAKE_BINARY_DIR}/${ANALYZER_DESTINATION}>)
endfunction()
