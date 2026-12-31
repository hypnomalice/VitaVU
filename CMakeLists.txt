# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

option(VITAVU_HOST_ONLY "Build host-only VitaVU library and tests without VitaSDK" OFF)
option(VITAVU_BUILD_TESTS "Build VitaVU host unit tests" ON)

if(NOT VITAVU_HOST_ONLY AND DEFINED ENV{VITASDK} AND NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "$ENV{VITASDK}/share/vita.toolchain.cmake" CACHE PATH "VitaSDK toolchain file")
endif()

project(VitaVU VERSION 1.0.0 LANGUAGES C)

if(NOT VITAVU_HOST_ONLY AND NOT VITA)
    message(FATAL_ERROR "VitaVU requires the PS Vita (VitaSDK) toolchain (or pass -DVITAVU_HOST_ONLY=ON for host unit tests)")
endif()

add_library(VitaVU STATIC
    src/vvu_exec.c
    src/vvu_vif.c
)
add_library(VitaVU::VitaVU ALIAS VitaVU)

set_target_properties(VitaVU PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
)

target_include_directories(VitaVU
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

if(VITAVU_HOST_ONLY)
    target_compile_definitions(VitaVU PUBLIC VITAVU_HOST_ONLY=1)
    target_compile_options(VitaVU PRIVATE -Wall -Wextra -Werror -Wno-unused-parameter)
    target_link_libraries(VitaVU PUBLIC m)
else()
    target_compile_options(VitaVU PRIVATE
        -Wall -Wextra -Werror -Wno-unused-parameter
        -ffunction-sections -fdata-sections
        -mcpu=cortex-a9 -mtune=cortex-a9 -mfpu=neon
        -fomit-frame-pointer -fno-math-errno -fno-trapping-math
    )
    target_link_libraries(VitaVU PUBLIC m)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(TARGETS VitaVU
    EXPORT VitaVUTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/vitavu DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT VitaVUTargets
    FILE VitaVUTargets.cmake
    NAMESPACE VitaVU::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VitaVU
)
configure_package_config_file(
    cmake/VitaVUConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/VitaVUConfig.cmake"
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VitaVU
)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/VitaVUConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/VitaVUConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/VitaVUConfigVersion.cmake"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VitaVU
)
configure_file(
    cmake/vitavu.pc.in
    "${CMAKE_CURRENT_BINARY_DIR}/vitavu.pc"
    @ONLY
)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/vitavu.pc"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig
)

if(VITAVU_HOST_ONLY AND VITAVU_BUILD_TESTS)
    enable_testing()
    find_package(Python3 COMPONENTS Interpreter REQUIRED)

    foreach(t test_vvu_exec test_vvu_vif)
        add_executable(${t} tests/${t}.c)
        target_link_libraries(${t} PRIVATE VitaVU)
        target_compile_options(${t} PRIVATE -UNDEBUG -Wall -Wextra -Werror -Wno-unused-parameter)
        add_test(NAME ${t} COMMAND ${t})
    endforeach()

    # End-to-end VU1 microcode -> AOT NEON C lifter verification
    set(VVU_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated_vu")
    set(VVU_GEN_C "${VVU_GEN_DIR}/test_vu1_lifted.c")
    set(VVU_GEN_BIN "${VVU_GEN_DIR}/test_vu1_prog.bin")
    file(MAKE_DIRECTORY "${VVU_GEN_DIR}")

    add_custom_command(
        OUTPUT "${VVU_GEN_C}" "${VVU_GEN_BIN}"
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/vvu_recomp.py"
                --selftest-emit "${VVU_GEN_BIN}" --out "${VVU_GEN_C}" --prefix test_vu1
        DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tools/vvu_recomp.py"
        COMMENT "Assembling & lifting VU1 test microprogram via vvu_recomp.py"
    )

    add_executable(test_vvu_recomp tests/test_vvu_recomp.c "${VVU_GEN_C}")
    target_link_libraries(test_vvu_recomp PRIVATE VitaVU)
    target_include_directories(test_vvu_recomp PRIVATE "${VVU_GEN_DIR}")
    target_compile_options(test_vvu_recomp PRIVATE -UNDEBUG -Wall -Wextra -Werror -Wno-unused-parameter)
    add_test(NAME test_vvu_recomp COMMAND test_vvu_recomp)
endif()
