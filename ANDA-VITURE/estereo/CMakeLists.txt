# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(anda_viture_display LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT VITURE_SDK_ROOT)
    if(DEFINED ENV{VITURE_SDK_ROOT})
        set(VITURE_SDK_ROOT "$ENV{VITURE_SDK_ROOT}")
    else()
        message(FATAL_ERROR "Define VITURE_SDK_ROOT con la ruta del SDK Linux ARM64 de VITURE.")
    endif()
endif()

if(NOT RAYLIB_SOURCE_DIR)
    set(RAYLIB_SOURCE_DIR "${VITURE_SDK_ROOT}/unoq-compat/external/raylib")
endif()

if(NOT EXISTS "${VITURE_SDK_ROOT}/include/viture_glasses_provider.h")
    message(FATAL_ERROR "No se encontraron los headers del SDK en VITURE_SDK_ROOT.")
endif()
if(NOT EXISTS "${VITURE_SDK_ROOT}/aarch64/libglasses.so")
    message(FATAL_ERROR "No se encontró aarch64/libglasses.so en VITURE_SDK_ROOT.")
endif()
if(NOT EXISTS "${RAYLIB_SOURCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "Falta raylib en ${RAYLIB_SOURCE_DIR}.")
endif()

set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
option(ANDA_VITURE_USE_DRM "Render directly to the UNO Q display without X11" ON)
if(ANDA_VITURE_USE_DRM)
    # SSH and App Lab sessions do not have the local X server that owns the
    # USB-C display. Raylib's DRM/KMS backend drives the connected panel directly.
    set(PLATFORM DRM CACHE STRING "Raylib platform" FORCE)
    add_compile_definitions(ANDA_PLATFORM_DRM DEFAULT_GRAPHIC_DEVICE_DRM=\"/dev/dri/card0\")
else()
    set(PLATFORM Desktop CACHE STRING "Raylib platform" FORCE)
endif()
set(RAYLIB_DRM_ARCHIVE "" CACHE FILEPATH "Optional existing Raylib archive built with PLATFORM=DRM")
if(RAYLIB_DRM_ARCHIVE)
    if(NOT ANDA_VITURE_USE_DRM)
        message(FATAL_ERROR "RAYLIB_DRM_ARCHIVE requires the DRM backend")
    endif()
    find_library(ANDA_GLES NAMES GLESv2 libGLESv2.so.2 REQUIRED)
    find_library(ANDA_EGL NAMES EGL libEGL.so.1 REQUIRED)
    find_library(ANDA_DRM NAMES drm libdrm.so.2 REQUIRED)
    find_library(ANDA_GBM NAMES gbm libgbm.so.1 REQUIRED)
    add_library(raylib STATIC IMPORTED)
    set_target_properties(raylib PROPERTIES
        IMPORTED_LOCATION "${RAYLIB_DRM_ARCHIVE}"
        INTERFACE_INCLUDE_DIRECTORIES "${RAYLIB_SOURCE_DIR}/src"
        INTERFACE_LINK_LIBRARIES "${ANDA_GLES};${ANDA_EGL};${ANDA_DRM};${ANDA_GBM};atomic;m;dl")
else()
    add_subdirectory("${RAYLIB_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/raylib")
endif()

add_library(viture_glasses SHARED IMPORTED GLOBAL)
set_target_properties(viture_glasses PROPERTIES
    IMPORTED_LOCATION "${VITURE_SDK_ROOT}/aarch64/libglasses.so"
    INTERFACE_INCLUDE_DIRECTORIES "${VITURE_SDK_ROOT}/include")

add_executable(anda-viture
    main.cpp
    "${VITURE_SDK_ROOT}/unoq-compat/glasses-demo/device_enum.cpp")
target_include_directories(anda-viture PRIVATE
    "${VITURE_SDK_ROOT}/unoq-compat/glasses-demo"
    "/usr/include/hidapi")
find_package(Threads REQUIRED)
target_link_libraries(anda-viture PRIVATE viture_glasses raylib hidapi-libusb Threads::Threads)
target_compile_definitions(anda-viture PRIVATE
    ANDA_VITURE_CALIBRATION_DEFAULT=\"${CMAKE_CURRENT_SOURCE_DIR}/calibration/luma-ultra-640x480.json\")
set_target_properties(anda-viture PROPERTIES
    BUILD_RPATH "${VITURE_SDK_ROOT}/aarch64"
    INSTALL_RPATH "${VITURE_SDK_ROOT}/aarch64")
