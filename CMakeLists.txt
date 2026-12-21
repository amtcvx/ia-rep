cmake_minimum_required(VERSION 3.16)
project(fpv_fhss CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# devourer source tree (headers + examples/common helpers): the git submodule.
set(DEVOURER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/devourer" CACHE PATH "devourer source tree")
# Optional: a prebuilt libdevourer.a. Empty = build it from DEVOURER_DIR.
set(DEVOURER_LIB "" CACHE FILEPATH "prebuilt libdevourer.a")

find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(libusb REQUIRED IMPORTED_TARGET libusb-1.0)

if(DEVOURER_LIB)
  add_library(devourer STATIC IMPORTED)
  set_target_properties(devourer PROPERTIES IMPORTED_LOCATION "${DEVOURER_LIB}")
  target_include_directories(devourer INTERFACE ${DEVOURER_DIR}/src ${DEVOURER_DIR}/hal)
  target_link_libraries(devourer INTERFACE PkgConfig::libusb Threads::Threads)
  # Match the chip set the .a was built with (Jaguar1 for RTL8812AU).
  target_compile_definitions(devourer INTERFACE DEVOURER_HAVE_JAGUAR1=1)
else()
  # Jaguar1 only (RTL8812AU) keeps the build small; turn others back on if needed.
  foreach(opt DEVOURER_8814 DEVOURER_JAGUAR2_8822B DEVOURER_JAGUAR2_8821C
              DEVOURER_JAGUAR3_8822C DEVOURER_JAGUAR3_8822E DEVOURER_8733B
              DEVOURER_KESTREL_8852B DEVOURER_KESTREL_8852C)
    set(${opt} OFF CACHE BOOL "" FORCE)
  endforeach()
  add_subdirectory(${DEVOURER_DIR} devourer EXCLUDE_FROM_ALL)
endif()

# Demo-side helpers we reuse: env-driven DeviceConfig/logging, USB selection.
add_library(devourer_common STATIC
  ${DEVOURER_DIR}/examples/common/env_config.cpp
  ${DEVOURER_DIR}/examples/common/usb_select.cpp)
target_include_directories(devourer_common PUBLIC ${DEVOURER_DIR}/examples/common)
target_link_libraries(devourer_common PUBLIC devourer PkgConfig::libusb Threads::Threads)

foreach(app fpv fpv_ssh fpv_ssh_multi fpv_ssh_telem fpv_ssh_telem_multi fpv_ssh_telem_swarm)
  add_executable(${app} src/${app}.cpp)
  target_link_libraries(${app} PRIVATE devourer_common devourer
                        PkgConfig::libusb Threads::Threads)
endforeach()
