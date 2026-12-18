cmake_minimum_required(VERSION 3.5.1)
project(Jpeg_Rgbd_Align)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(SCEPTER_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." CACHE PATH "Scepter SDK root directory")
set(SCEPTER_AARCH64_LIB_DIR "${SCEPTER_ROOT}/Lib" CACHE PATH "Directory holding libScepter_api.so built for AArch64")
#set(RK_MPP_INCLUDE_DIR "/usr/include/rockchip" CACHE PATH "Rollchip MPP include dir, holds rk_mpi.h")
find_path(RK_MPP_INCLUDE_DIR
    NAMES rk_mpi.h
    PATH_SUFFIXES rockchip
    DOC "Rockchip MPP include dir, holds rk_mpi.h"
)
#set(RK_MPP_LIB_DIR "/usr/lib" CACHE PATH "Rollchip MPP library dir, holds librockchip_mpp.so")
find_library(RK_MPP_LIBRARY
    NAMES rockchip_mpp rk_mpi
    PATH_SUFFIXES rockchip
    DOC "Rockchip MPP library, librk_mpi.so / librockchip_mpp.so"
)
#set(RK_RGA_INCLUDE_DIR "/usr/include/rockchip" CACHE PATH "Rollchip RGA include dir, holds im2d.h / rga.h")
find_path(RK_RGA_INCLUDE_DIR
    NAMES im2d.h rga.h
    PATH_SUFFIXES rga
    DOC "Rockchip RGA include dir, holds im2d.h / rga.h"
)
#set(RK_RGA_LIB_DIR "/usr/lib" CACHE PATH "Rollchip RGA library dir, holds librga.so")

find_library(RK_RGA_LIBRARY
    NAMES rga
    PATH_SUFFIXES rga
    DOC "Rockchip RGA library, librga.so"
)

# 检查一下，找不到就明确报错，别默默继续
if(NOT RK_MPP_INCLUDE_DIR OR NOT RK_MPP_LIBRARY)
    message(FATAL_ERROR "Rockchip MPP not found in sysroot: ${CMAKE_SYSROOT}")
endif()
if(NOT RK_RGA_INCLUDE_DIR OR NOT RK_RGA_LIBRARY)
    message(FATAL_ERROR "Rockchip RGA not found in sysroot: ${CMAKE_SYSROOT}")
endif()

include_directories(
	"${CMAKE_CURRENT_SOURCE_DIR}"
	"${CMAKE_CURRENT_SOURCE_DIR}/thirdparty"
	"${SCEPTER_ROOT}/Include"
	"${RK_MPP_INCLUDE_DIR}"
	"${RK_RGA_INCLUDE_DIR}"
)

link_directories(
	"${SCEPTER_AARCH64_LIB_DIR}"
	"${RK_MPP_LIB_DIR}"
	"${RK_RGA_LIB_DIR}"
)

add_compile_options(-Wall -O2)

add_executable(${PROJECT_NAME}
	main.cpp
	rk_mpi_decoder.cpp
)

target_link_libraries(${PROJECT_NAME}
	Scepter_api
	rgbd_align
	rockchip_mpp
	rga
	pthread
	rt
)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
