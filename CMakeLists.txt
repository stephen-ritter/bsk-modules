cmake_minimum_required(VERSION 3.26)
project(bsk_modules LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module NumPy)
execute_process(
  COMMAND "${Python3_EXECUTABLE}" -c "import bsk_sdk; print(bsk_sdk.cmake_config_dir(), end='')"
  OUTPUT_VARIABLE bsk_sdk_dir
  RESULT_VARIABLE rc)
if(NOT rc EQUAL 0 OR bsk_sdk_dir STREQUAL "")
  message(FATAL_ERROR "bsk-sdk was not found in the active Python environment")
endif()
file(TO_CMAKE_PATH "${bsk_sdk_dir}" bsk_sdk_dir)
set(bsk-sdk_DIR "${bsk_sdk_dir}")
find_package(bsk-sdk CONFIG REQUIRED)

# ZeroMQ, linked in so the wheel needs no system library.
include(FetchContent)
set(BUILD_SHARED OFF CACHE BOOL "" FORCE)
set(BUILD_STATIC ON CACHE BOOL "" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(ZMQ_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(WITH_PERF_TOOL OFF CACHE BOOL "" FORCE)
set(WITH_DOCS OFF CACHE BOOL "" FORCE)
set(WITH_LIBSODIUM OFF CACHE BOOL "" FORCE)
set(WITH_LIBBSD OFF CACHE BOOL "" FORCE)
set(WITH_TLS OFF CACHE BOOL "" FORCE)
set(ENABLE_WS OFF CACHE BOOL "" FORCE)
set(ENABLE_CURVE OFF CACHE BOOL "" FORCE)
set(ENABLE_CPACK OFF CACHE BOOL "" FORCE)
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
FetchContent_Declare(
  libzmq
  URL https://github.com/zeromq/libzmq/releases/download/v4.3.5/zeromq-4.3.5.tar.gz
  URL_HASH SHA256=6653ef5910f17954861fe72332e68b03ca6e4d9c7160eb3a8de5a5a913bfab43
  EXCLUDE_FROM_ALL)
FetchContent_MakeAvailable(libzmq)

set(EXTENSION_PKG_DIR "${SKBUILD_PLATLIB_DIR}/bsk_modules")
bsk_add_extension_compatibility_guard(EXTENSION_NAME "bsk_modules" OUTPUT_DIR "${EXTENSION_PKG_DIR}")

# Every folder of modules/ is a module; its messages/ join the package's one messaging package.
file(GLOB message_headers CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/modules/*/messages/*MsgPayload.h")
file(GLOB message_dirs CONFIGURE_DEPENDS LIST_DIRECTORIES true "${CMAKE_CURRENT_SOURCE_DIR}/modules/*/messages")
bsk_generate_messages(
  OUTPUT_DIR "${EXTENSION_PKG_DIR}/messaging"
  MSG_HEADERS ${message_headers})

# add_basilisk_module(<name> [LINK_LIBS ...]): builds modules/<name>/*.cpp and <name>.i.
function(add_basilisk_module name)
  cmake_parse_arguments(ARG "" "" "LINK_LIBS" ${ARGN})
  set(dir "${CMAKE_CURRENT_SOURCE_DIR}/modules/${name}")
  file(GLOB sources CONFIGURE_DEPENDS "${dir}/*.cpp")
  bsk_add_swig_module(
    TARGET ${name}
    INTERFACE "${dir}/${name}.i"
    SOURCES ${sources}
    INCLUDE_DIRS "${dir}" ${message_dirs}
    LINK_LIBS ${ARG_LINK_LIBS}
    OUTPUT_DIR "${EXTENSION_PKG_DIR}")
endfunction()

add_basilisk_module(lidar LINK_LIBS libzmq-static)
add_basilisk_module(tracker)
