# pl-modbus: Modbus server and client (RTU, ASCII, TCP).
#
# Target: pl::modbus. Warnings, sanitizers and tests are private to this project and do not affect a
# parent project.

cmake_minimum_required(VERSION 3.25)
project(pl_modbus VERSION 0.1.0 LANGUAGES C)

# Directory scope, does not affect a parent project.
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PL_MODBUS_WARNINGS_AS_ERRORS "Treat warnings in pl-modbus's own targets as errors"
       ${PROJECT_IS_TOP_LEVEL})
set(PL_MODBUS_SANITIZERS "" CACHE STRING
    "Sanitizers for pl-modbus's tests, e.g. address,undefined or thread")

if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_CROSSCOMPILING)
    set(pl_modbus_tests_default ON)
    # C++ is used to verify the headers only.
    set(PL_MODBUS_CXX ON)
    enable_language(CXX)
else()
    set(pl_modbus_tests_default OFF)
endif()
option(PL_MODBUS_BUILD_TESTS "Build pl-modbus's tests" ${pl_modbus_tests_default})
option(PL_MODBUS_BUILD_INTEROP "Add the tests against pymodbus, requires uv, host only" OFF)

if(PL_MODBUS_BUILD_TESTS)
    # Set before pl is added, so that all code is instrumented.
    if(PL_MODBUS_SANITIZERS)
        add_compile_options(-fsanitize=${PL_MODBUS_SANITIZERS} -fno-sanitize-recover=all
                            -fno-omit-frame-pointer)
        add_link_options(-fsanitize=${PL_MODBUS_SANITIZERS})
    endif()
    enable_testing()
endif()

# Use pl from the parent project if available, otherwise the submodule.
if(NOT TARGET pl::crc)
    add_subdirectory(external/pl)
endif()

# Private to the targets of this project.
add_library(pl_modbus_warnings INTERFACE)
target_compile_options(pl_modbus_warnings INTERFACE
    -Wall -Wextra -Wshadow -Wdouble-promotion -Wpedantic -Wconversion
    $<$<COMPILE_LANGUAGE:C>:-Wstrict-prototypes>
    $<$<COMPILE_LANGUAGE:C>:-Wmissing-prototypes>
    $<$<BOOL:${PL_MODBUS_WARNINGS_AS_ERRORS}>:-Werror>)

include(cmake/targets.cmake)

add_subdirectory(core)
if(PL_MODBUS_BUILD_TESTS AND PL_MODBUS_BUILD_INTEROP)
    add_subdirectory(tests)
endif()
