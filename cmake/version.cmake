# Derive the firmware version from the nearest git tag (vMAJOR.MINOR.PATCH).
# Falls back to the project() version when there is no tag.
set(FW_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(FW_VERSION_MINOR ${PROJECT_VERSION_MINOR})
set(FW_VERSION_PATCH ${PROJECT_VERSION_PATCH})
set(FW_GIT_HASH "unknown")

find_package(Git QUIET)
if(GIT_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} describe --tags --match "v[0-9]*" --abbrev=0
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE _tag OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(_tag MATCHES "^v([0-9]+)\\.([0-9]+)\\.([0-9]+)")
        set(FW_VERSION_MAJOR ${CMAKE_MATCH_1})
        set(FW_VERSION_MINOR ${CMAKE_MATCH_2})
        set(FW_VERSION_PATCH ${CMAKE_MATCH_3})
    endif()
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse --short=10 HEAD
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE _hash OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(_hash)
        set(FW_GIT_HASH ${_hash})
    endif()
endif()

set(FW_VERSION_DEFINES
    FW_VERSION_MAJOR=${FW_VERSION_MAJOR}
    FW_VERSION_MINOR=${FW_VERSION_MINOR}
    FW_VERSION_PATCH=${FW_VERSION_PATCH}
    FW_GIT_HASH="${FW_GIT_HASH}")

message(STATUS "Firmware version ${FW_VERSION_MAJOR}.${FW_VERSION_MINOR}.${FW_VERSION_PATCH} (${FW_GIT_HASH})")
