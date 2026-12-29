cmake_minimum_required(VERSION 3.20)

project(Netivex
    VERSION 0.0.1
    LANGUAGES C
)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# Compiler warnings
function(netivex_warnings target)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE
            -Wall
            -Wextra
            -Wpedantic
            -Werror
        )
    endif()
endfunction()

# Core static library
add_library(netivex_core STATIC
    src/core/protocol.c
    src/core/serialization.c
)

target_include_directories(netivex_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
)

netivex_warnings(netivex_core)

# Unit tests
include(CTest)

if(BUILD_TESTING)

    add_executable(test_protocol
        tests/test_protocol.c
    )

    target_link_libraries(test_protocol
        PRIVATE netivex_core
    )

    add_executable(test_serialization
        tests/test_serialization.c
    )

    target_link_libraries(test_serialization
        PRIVATE netivex_core
    )

    foreach(target test_protocol test_serialization)

        netivex_warnings(${target})

        # Keep assertions enabled in tests
        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(${target} PRIVATE -UNDEBUG)
        endif()

    endforeach()

    add_test(NAME protocol COMMAND test_protocol)

    add_test(NAME serialization COMMAND test_serialization)

endif()
