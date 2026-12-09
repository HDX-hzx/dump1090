cmake_minimum_required(VERSION 3.16)

project(dump1090 LANGUAGES C)

find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
pkg_check_modules(RTLSDR REQUIRED IMPORTED_TARGET librtlsdr)
pkg_check_modules(UHD REQUIRED IMPORTED_TARGET uhd)  # UHD 4.x 查找和链接

add_executable(dump1090
    dump1090.c
    tx_async.c
    tx_async.h
    tx_worker.c
    tx_worker.h
    lifecycle.c
    lifecycle.h
    tx_iq.c
    tx_iq.h
    tx_queue.c
    tx_queue.h
    adsb_tx.c
    adsb_tx.h
    interactive_tx.c
    interactive_tx.h
    rx_group.c
    rx_group.h
    rx_iq.c
    rx_iq.h
    anet.c
    anet.h
)

target_compile_features(dump1090 PRIVATE c_std_99)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(dump1090 PRIVATE -Wall -Wextra)
endif()

target_link_libraries(dump1090 PRIVATE
    PkgConfig::RTLSDR
    PkgConfig::UHD
    Threads::Threads
    m
)

add_executable(adsb_mock
    adsb_mock.c interactive_tx.c adsb_tx.c tx_iq.c rx_group.c
)
add_dependencies(adsb_mock dump1090)
target_compile_features(adsb_mock PRIVATE c_std_99)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(adsb_mock PRIVATE -Wall -Wextra)
endif()
target_link_libraries(adsb_mock PRIVATE m)

# dump1090 opens this file relative to its working directory when the HTTP
# server is enabled. Keeping a copy beside the executable makes runs from a
# CMake/CLion build directory work without additional setup.
add_custom_command(TARGET dump1090 POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/gmap.html"
            "$<TARGET_FILE_DIR:dump1090>/gmap.html"
    VERBATIM
)

include(CTest)

if(BUILD_TESTING)
    add_executable(test_tx_async
        test_tx_async.c
        tx_async.c
        tx_async.h
    )
    target_compile_features(test_tx_async PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_tx_async PRIVATE -Wall -Wextra)
    endif()
    target_link_libraries(test_tx_async PRIVATE PkgConfig::UHD)

    add_test(NAME tx_async_classification COMMAND test_tx_async)

    add_executable(test_lifecycle
        test_lifecycle.c
        tx_worker.c
        tx_worker.h
        lifecycle.c
        lifecycle.h
        tx_async.h
    )
    target_compile_features(test_lifecycle PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_lifecycle PRIVATE -Wall -Wextra)
    endif()
    target_link_libraries(test_lifecycle PRIVATE PkgConfig::UHD Threads::Threads)
    add_test(NAME lifecycle_simulation COMMAND test_lifecycle)

    add_executable(test_tx_iq
        test_tx_iq.c
        tx_iq.c
        tx_iq.h
    )
    target_compile_features(test_tx_iq PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_tx_iq PRIVATE -Wall -Wextra)
    endif()
    add_test(NAME tx_iq_file_conversion COMMAND test_tx_iq)

    add_executable(test_tx_worker_iq
        test_tx_worker_iq.c
        tx_worker.c
        tx_worker.h
        tx_iq.c
        tx_iq.h
        tx_async.h
    )
    target_compile_features(test_tx_worker_iq PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_tx_worker_iq PRIVATE -Wall -Wextra)
    endif()
    target_link_libraries(test_tx_worker_iq PRIVATE PkgConfig::UHD)
    add_test(NAME tx_worker_iq_mock_backend COMMAND test_tx_worker_iq)

    add_executable(test_adsb_tx
        test_adsb_tx.c
        adsb_tx.c
        tx_iq.c
    )
    target_compile_features(test_adsb_tx PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_adsb_tx PRIVATE -Wall -Wextra)
    endif()
    target_link_libraries(test_adsb_tx PRIVATE m)
    add_test(NAME adsb_tx_encoding COMMAND test_adsb_tx)

    add_executable(test_tx_queue
        test_tx_queue.c
        tx_queue.c
        tx_iq.c
    )
    target_compile_features(test_tx_queue PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_tx_queue PRIVATE -Wall -Wextra)
    endif()
    target_link_libraries(test_tx_queue PRIVATE Threads::Threads)
    add_test(NAME tx_task_queue COMMAND test_tx_queue)

    add_executable(test_interactive_tx
        test_interactive_tx.c
        interactive_tx.c
        adsb_tx.c
        tx_iq.c
    )
    target_compile_features(test_interactive_tx PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_interactive_tx PRIVATE -Wall -Wextra)
    endif()
    target_link_libraries(test_interactive_tx PRIVATE m)
    add_test(NAME interactive_tx_submission COMMAND test_interactive_tx)

    add_executable(test_position_decode
        test_position_decode.c
        adsb_tx.c
        tx_iq.c
        rx_iq.c
    )
    add_dependencies(test_position_decode dump1090)
    target_compile_features(test_position_decode PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_position_decode PRIVATE -Wall -Wextra)
    endif()
    target_link_libraries(test_position_decode PRIVATE m)
    add_test(NAME position_decode_loopback COMMAND test_position_decode)
    set_tests_properties(position_decode_loopback PROPERTIES
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
        TIMEOUT 10
    )

    add_executable(test_rx_group
        test_rx_group.c
        rx_group.c
        adsb_tx.c
        tx_iq.c
    )
    target_compile_features(test_rx_group PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_rx_group PRIVATE -Wall -Wextra)
    endif()
    target_link_libraries(test_rx_group PRIVATE m)
    add_test(NAME grouped_rx_mock COMMAND test_rx_group)
    set_tests_properties(grouped_rx_mock PROPERTIES TIMEOUT 5)

    add_executable(test_mock_console test_mock_console.c)
    add_dependencies(test_mock_console adsb_mock)
    target_compile_features(test_mock_console PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_mock_console PRIVATE -Wall -Wextra)
    endif()
    add_test(NAME mock_console_groups COMMAND test_mock_console)
    set_tests_properties(mock_console_groups PROPERTIES
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
        TIMEOUT 10
    )

    set(TX_IQ_LOOPBACK_VECTOR
        "${CMAKE_CURRENT_SOURCE_DIR}/Samples.iq8s")
    if(NOT EXISTS "${TX_IQ_LOOPBACK_VECTOR}")
        set(TX_IQ_LOOPBACK_VECTOR
            "${CMAKE_CURRENT_SOURCE_DIR}/../ADSB-Out-master/Samples.iq8s")
    endif()
    add_executable(test_tx_iq_loopback
        test_tx_iq_loopback.c
        tx_iq.c
        tx_iq.h
    )
    add_dependencies(test_tx_iq_loopback dump1090)
    target_compile_features(test_tx_iq_loopback PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_tx_iq_loopback PRIVATE -Wall -Wextra)
    endif()
    add_test(
        NAME tx_iq_software_loopback
        COMMAND test_tx_iq_loopback
                "${TX_IQ_LOOPBACK_VECTOR}"
                "$<TARGET_FILE:dump1090>"
    )
    set_tests_properties(tx_iq_software_loopback PROPERTIES
        SKIP_RETURN_CODE 77
        TIMEOUT 10
    )

    add_executable(test_signals test_signals.c)
    add_dependencies(test_signals dump1090)
    target_compile_features(test_signals PRIVATE c_std_99)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_signals PRIVATE -Wall -Wextra)
    endif()
    add_test(NAME signal_shutdown COMMAND test_signals)
    set_tests_properties(signal_shutdown PROPERTIES TIMEOUT 10)

    add_test(
        NAME decode_sample
        COMMAND dump1090
                --ifile "${CMAKE_CURRENT_SOURCE_DIR}/testfiles/modes1.bin"
                --stats
    )
    set_tests_properties(decode_sample PROPERTIES
        PASS_REGULAR_EXPRESSION "217 total usable messages"
        TIMEOUT 10
    )
endif()
