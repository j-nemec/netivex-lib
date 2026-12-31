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
    add_executable(test_queue_wait
    	tests/test_queue_wait.c
    )

    target_include_directories(test_queue_wait PRIVATE
    	src/dobot
    	src/transport
    )
    target_link_libraries(test_queue_wait PRIVATE netivex)
    netivex_warnings(test_queue_wait)
    add_test(NAME queue_wait COMMAND test_queue_wait)
    add_executable(test_ptp tests/test_ptp.c)

    target_include_directories(test_ptp PRIVATE
    	src/dobot
    	src/transport
    )

    target_link_libraries(test_ptp PRIVATE netivex)
    netivex_warnings(test_ptp)
    add_test(NAME ptp COMMAND test_ptp)

endif()
# Linux serial transport
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")

    add_library(netivex_transport STATIC
        src/transport/serial_posix.c
    )

    target_include_directories(netivex_transport PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src/transport
    )

    netivex_warnings(netivex_transport)

    add_executable(serial_probe
        examples/serial_probe.c
    )

    target_link_libraries(serial_probe
        PRIVATE netivex_transport
    )

    netivex_warnings(serial_probe)

    if(BUILD_TESTING)

        add_executable(test_transport
            tests/test_transport.c
        )

        target_link_libraries(test_transport
            PRIVATE netivex_transport
        )

        netivex_warnings(test_transport)

        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(test_transport
                PRIVATE -UNDEBUG
            )
        endif()

        add_test(NAME transport COMMAND test_transport)
        add_executable(test_alarms tests/test_alarms.c)
        target_link_libraries(test_alarms PRIVATE netivex)
        netivex_warnings(test_alarms)
        add_test(NAME alarms COMMAND test_alarms)
    endif()

    # Transaction layer
    add_library(netivex_transaction STATIC
        src/core/transaction.c
    )

    target_link_libraries(netivex_transaction PUBLIC
        netivex_core
        netivex_transport
    )

    netivex_warnings(netivex_transaction)

    # Hardware GetPose probe
    add_executable(get_pose_probe
        examples/get_pose_probe.c
    )

    target_link_libraries(get_pose_probe PRIVATE
        netivex_transaction
    )

    netivex_warnings(get_pose_probe)

    # Transaction test
    if(BUILD_TESTING)

        add_executable(test_transaction
            tests/test_transaction.c
        )

        target_link_libraries(test_transaction PRIVATE
            netivex_transaction
        )

        netivex_warnings(test_transaction)

        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(test_transaction
                PRIVATE -UNDEBUG
            )
        endif()

        add_test(NAME transaction COMMAND test_transaction)

    endif()

    # Netivex public library
    set(NETIVEX_DOBOT_SOURCES
        src/dobot/device.c
        src/dobot/pose.c
        src/dobot/alarms.c
        src/dobot/queue.c
        src/dobot/home.c
        src/dobot/ptp.c
        src/dobot/suction.c
        src/dobot/io.c
        src/dobot/motion.c
    )

    add_library(netivex STATIC ${NETIVEX_DOBOT_SOURCES})

    target_include_directories(netivex PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(netivex PRIVATE
        netivex_transaction
    )

    netivex_warnings(netivex)

    # Position-independent code for shared library dependencies
    set_target_properties(
        netivex_core
        netivex_transport
        netivex_transaction
        PROPERTIES POSITION_INDEPENDENT_CODE ON
    )

    # Netivex shared library
    add_library(netivex_shared SHARED ${NETIVEX_DOBOT_SOURCES})

    target_include_directories(netivex_shared PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(netivex_shared PRIVATE
        netivex_transaction
        m
    )

    set_target_properties(netivex_shared PROPERTIES
        OUTPUT_NAME netivex
        VERSION ${PROJECT_VERSION}
        SOVERSION 0
    )

    netivex_warnings(netivex_shared)

    if(BUILD_TESTING)
        add_executable(test_suction
            tests/test_suction.c
        )

        target_include_directories(test_suction PRIVATE
            src/dobot
            src/transport
        )

        target_link_libraries(test_suction PRIVATE netivex)
        netivex_warnings(test_suction)
        add_test(NAME suction COMMAND test_suction)

        add_executable(test_io tests/test_io.c)

        target_include_directories(test_io PRIVATE
            src/dobot
            src/transport
        )

        target_link_libraries(test_io PRIVATE netivex)
        netivex_warnings(test_io)
        add_test(NAME io COMMAND test_io)

        add_executable(test_queue_control tests/test_queue_control.c)

        target_include_directories(test_queue_control PRIVATE
            src/dobot
            src/transport
        )

        target_link_libraries(test_queue_control PRIVATE netivex)
        netivex_warnings(test_queue_control)
        add_test(NAME queue_control COMMAND test_queue_control)

        add_executable(test_communication tests/test_communication.c)

        target_include_directories(test_communication PRIVATE
            src/dobot
            src/transport
        )

        target_link_libraries(test_communication PRIVATE netivex)
        netivex_warnings(test_communication)
        add_test(NAME communication COMMAND test_communication)

        add_executable(test_motion tests/test_motion.c)

        target_include_directories(test_motion PRIVATE
            src/dobot
            src/transport
        )

        target_link_libraries(test_motion PRIVATE netivex)
        netivex_warnings(test_motion)
        add_test(NAME motion COMMAND test_motion)
        set_tests_properties(motion PROPERTIES TIMEOUT 20)

        add_executable(dobot_highlevel examples/dobot_highlevel.c)

        target_link_libraries(dobot_highlevel PRIVATE netivex m)
        netivex_warnings(dobot_highlevel)

    endif()



    # Example using public API
    add_executable(dobot_pose
        examples/dobot_pose.c
    )

    target_link_libraries(dobot_pose PRIVATE
        netivex
    )

    netivex_warnings(dobot_pose)

    add_executable(dobot_alarms examples/dobot_alarms.c)

    target_link_libraries(dobot_alarms PRIVATE netivex)

    netivex_warnings(dobot_alarms)
    add_executable(dobot_clear_alarms
    	examples/dobot_clear_alarms.c
    )

    target_link_libraries(dobot_clear_alarms PRIVATE netivex)
    netivex_warnings(dobot_clear_alarms)

    add_executable(dobot_queue_index
    	examples/dobot_queue_index.c
    )

    target_link_libraries(dobot_queue_index PRIVATE netivex)
    netivex_warnings(dobot_queue_index)

    add_executable(dobot_queue_control
    	examples/dobot_queue_control.c
    )

    target_link_libraries(dobot_queue_control PRIVATE netivex)
    netivex_warnings(dobot_queue_control)

    add_executable(dobot_home examples/dobot_home.c)

    target_link_libraries(dobot_home PRIVATE netivex)
    netivex_warnings(dobot_home)

    add_executable(dobot_ptp_common
    	examples/dobot_ptp_common.c
    )

    target_link_libraries(dobot_ptp_common PRIVATE netivex m)
    netivex_warnings(dobot_ptp_common)
    add_executable(dobot_movj examples/dobot_movj.c)

    target_link_libraries(dobot_movj PRIVATE netivex m)
    netivex_warnings(dobot_movj)

    add_executable(dobot_movl examples/dobot_movl.c)

    target_link_libraries(dobot_movl PRIVATE netivex m)
    netivex_warnings(dobot_movl)

    add_executable(dobot_ptp_jump examples/dobot_ptp_jump.c)

    target_link_libraries(dobot_ptp_jump PRIVATE netivex m)
    netivex_warnings(dobot_ptp_jump)

    add_executable(dobot_jump examples/dobot_jump.c)

    target_link_libraries(dobot_jump PRIVATE netivex m)
    netivex_warnings(dobot_jump)

    add_executable(dobot_movl_relative examples/dobot_movl_relative.c)

    target_link_libraries(dobot_movl_relative PRIVATE netivex m)
    netivex_warnings(dobot_movl_relative)

    add_executable(dobot_ptp_joint examples/dobot_ptp_joint.c)

    target_link_libraries(dobot_ptp_joint PRIVATE netivex m)
    netivex_warnings(dobot_ptp_joint)

    add_executable(dobot_ptp_coordinate
    examples/dobot_ptp_coordinate.c)

    target_link_libraries(dobot_ptp_coordinate PRIVATE netivex m)
    netivex_warnings(dobot_ptp_coordinate)

    add_executable(dobot_suction examples/dobot_suction.c)

    target_link_libraries(dobot_suction PRIVATE netivex)
    netivex_warnings(dobot_suction)

    add_executable(dobot_digital_output
    examples/dobot_digital_output.c)

    target_link_libraries(dobot_digital_output PRIVATE netivex)
    netivex_warnings(dobot_digital_output)

    add_executable(dobot_adc examples/dobot_adc.c)

    target_link_libraries(dobot_adc PRIVATE netivex)
    netivex_warnings(dobot_adc)

    add_executable(dobot_adc_loopback examples/dobot_adc_loopback.c)

    target_link_libraries(dobot_adc_loopback PRIVATE netivex)
    netivex_warnings(dobot_adc_loopback)

    add_executable(dobot_force_stop examples/dobot_force_stop.c)

    target_link_libraries(dobot_force_stop PRIVATE netivex)
    netivex_warnings(dobot_force_stop)

    add_executable(dobot_queue_sequence examples/dobot_queue_sequence.c)

    target_link_libraries(dobot_queue_sequence PRIVATE netivex m)
    netivex_warnings(dobot_queue_sequence)

    add_executable(dobot_pick_place examples/dobot_pick_place.c)

    target_link_libraries(dobot_pick_place PRIVATE netivex m)
    netivex_warnings(dobot_pick_place)



endif()
