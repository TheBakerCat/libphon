cmake_minimum_required(VERSION 3.20)
project(libphon
    VERSION 0.1.1
    DESCRIPTION "Phon & OpenHaylou cross-platform audio device SDK (GATT, PEQ Studio, Smart ANC, Dual-Bank OTA, RCSP, UFW)"
    LANGUAGES C CXX
)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    set(PHON_STANDALONE ON)
else()
    set(PHON_STANDALONE OFF)
endif()

option(PHON_BUILD_TESTS "Build libphon unit tests" ON)
option(PHON_BUILD_SHARED "Build phon_core as a shared library" OFF)
option(PHON_INSTALL "Generate install targets for libphon" ${PHON_STANDALONE})

if(NOT TARGET phon::proto)
    set(PHON_PROTO_BUILD_TESTS OFF CACHE BOOL "Build phon-proto tests" FORCE)
    if(PHON_INSTALL)
        set(PHON_PROTO_INSTALL ON CACHE BOOL "Install phon-proto targets" FORCE)
    else()
        set(PHON_PROTO_INSTALL OFF CACHE BOOL "Install phon-proto targets" FORCE)
    endif()
    add_subdirectory(deps/phon-proto)
endif()

set(PHON_CORE_SOURCES
    src/crypto_hash.cpp
    src/device_registry.cpp
    src/protocol.cpp
    src/ufw.cpp
    src/rcsp_ota.cpp
    src/simulated_s40.cpp
    src/platform/transport_platform.cpp
    src/client.cpp
    src/phon_gatt.cpp
    src/crash_report.cpp
    src/peq_studio.cpp
    src/c_api.cpp
    src/sim_peer.cpp
)

if(PHON_BUILD_SHARED)
    add_library(phon_core SHARED ${PHON_CORE_SOURCES})
else()
    add_library(phon_core STATIC ${PHON_CORE_SOURCES})
endif()

add_library(phon::core ALIAS phon_core)
add_library(libphon::phon ALIAS phon_core)

set_target_properties(phon_core PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON
    EXPORT_NAME phon
)

target_include_directories(phon_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_compile_definitions(phon_core
    PRIVATE
        PHON_VERSION_STRING="${PROJECT_VERSION}"
)

if(MSVC)
    target_compile_options(phon_core PRIVATE /W4)
else()
    target_compile_options(phon_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

target_link_libraries(phon_core PUBLIC phon::proto)

find_package(Threads QUIET)
if(Threads_FOUND)
    target_link_libraries(phon_core PUBLIC Threads::Threads)
endif()

if(WIN32)
    target_link_libraries(phon_core PUBLIC ws2_32 bthprops)
endif()

if(PHON_BUILD_TESTS)
    enable_testing()
    add_executable(phon_core_tests
        tests/test_main.cpp
        tests/test_protocol_and_eq.cpp
        tests/test_registry_and_sim.cpp
        tests/test_ufw_and_ota.cpp
        tests/test_c_api.cpp
        tests/test_concurrency_stress.cpp
        tests/test_phon_gatt.cpp
        tests/test_v3_studio_and_sync.cpp
        tests/test_sync_reconcile.cpp
        tests/test_fuzz_parsers.cpp
    )
    set_target_properties(phon_core_tests PROPERTIES
        CXX_STANDARD 20
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF
        C_STANDARD 11
        C_STANDARD_REQUIRED ON
        C_EXTENSIONS OFF
    )
    if(MSVC)
        target_compile_options(phon_core_tests PRIVATE /W4)
    else()
        target_compile_options(phon_core_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    target_link_libraries(phon_core_tests PRIVATE phon::core)
    add_test(NAME phon_core_tests COMMAND phon_core_tests)
endif()

if(PHON_INSTALL)
    install(
        TARGETS phon_core
        EXPORT libphonTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )

    install(
        DIRECTORY include/
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    )

    install(
        EXPORT libphonTargets
        FILE libphonTargets.cmake
        NAMESPACE libphon::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/libphon
    )

    configure_package_config_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/libphonConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/libphonConfig.cmake
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/libphon
    )

    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/libphonConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion
    )

    install(
        FILES
            ${CMAKE_CURRENT_BINARY_DIR}/libphonConfig.cmake
            ${CMAKE_CURRENT_BINARY_DIR}/libphonConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/libphon
    )
endif()
