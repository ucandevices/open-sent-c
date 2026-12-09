cmake_minimum_required(VERSION 3.14)

project(SentAnalyzer CXX)

add_definitions(-DLOGIC2)
if(MSVC)
    # SDK classes export members without dll-interface; harmless here
    add_compile_options(/wd4251 /W3)
    add_definitions(-D_CRT_SECURE_NO_WARNINGS)
endif()

set(CMAKE_OSX_DEPLOYMENT_TARGET "10.14" CACHE STRING "Minimum supported MacOS version" FORCE)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Decoder core: no Saleae SDK, also used by the test program.
add_library(sent_decoder STATIC src/SentDecoder.cpp src/SentDecoder.h)
set_target_properties(sent_decoder PROPERTIES POSITION_INDEPENDENT_CODE ON CXX_STANDARD 11)

add_executable(sent_decode_cli test/sent_decode_cli.cpp)
target_link_libraries(sent_decode_cli PRIVATE sent_decoder)
set_target_properties(sent_decode_cli PROPERTIES CXX_STANDARD 11)

option(SENT_DECODER_ONLY "Build only the decoder core and test program (no Saleae SDK)" OFF)
if(SENT_DECODER_ONLY)
    return()
endif()

include(ExternalAnalyzerSDK)

set(SOURCES
    src/SentAnalyzer.cpp
    src/SentAnalyzer.h
    src/SentAnalyzerResults.cpp
    src/SentAnalyzerResults.h
    src/SentAnalyzerSettings.cpp
    src/SentAnalyzerSettings.h
    src/SentFrameText.cpp
    src/SentFrameText.h
    src/SentSimulationDataGenerator.cpp
    src/SentSimulationDataGenerator.h
)

add_analyzer_plugin(${PROJECT_NAME} SOURCES ${SOURCES})
target_link_libraries(${PROJECT_NAME} PRIVATE sent_decoder)
