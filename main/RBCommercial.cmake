# The traffic sources (RB-05, RB-07) and the licence key are closed: this repository has
# stubs of them, and the real files are in a private repository. The firmware, the host
# tests and the simulator include this file to choose between the two.
#
# RB_COMMERCIAL_DIR says where the private repository is, the first of:
#   1. -DRB_COMMERCIAL_DIR=<dir>, or OFF for the stubs
#   2. the environment variable RB_COMMERCIAL_DIR, the same values
#   3. ../rb-esp-commercial beside this repository, if it is there
# Without any of them: the stubs. A directory that lacks a file is an error, never a stub.
#
# Sets RB_COMMERCIAL_DIR (empty for the stubs) and, relative to main/ or absolute:
#   RB_TRAFFIC_SRCS    the parser, the traffic list and the radar
#   RB_BLUETOOTH_SRCS  the BLE client
# With the real files the includer must also define RB_COMMERCIAL_SOURCES=1 and add
# ${RB_COMMERCIAL_DIR}/RB to the include path.

set(RB_TRAFFIC_SRCS "RB/RB05_FlarmParser.c" "RB/RB05_Traffic.c" "RB/RB05_Radar.c")
set(RB_BLUETOOTH_SRCS "Bluetooth/RB05_ESP_Bluetooth.c")

set(rb_commercial "${RB_COMMERCIAL_DIR}")
if(rb_commercial STREQUAL "")
  set(rb_commercial "$ENV{RB_COMMERCIAL_DIR}")
endif()
if(rb_commercial STREQUAL "")
  get_filename_component(rb_sibling "${CMAKE_CURRENT_LIST_DIR}/../../rb-esp-commercial" ABSOLUTE)
  if(EXISTS "${rb_sibling}/RB/RB05_FlarmParser.c")
    set(rb_commercial "${rb_sibling}")
  endif()
endif()

if(rb_commercial STREQUAL "" OR rb_commercial STREQUAL "OFF")
  set(RB_COMMERCIAL_DIR "")
  message(STATUS "RB commercial sources: none, building the public stubs")
else()
  get_filename_component(RB_COMMERCIAL_DIR "${rb_commercial}" ABSOLUTE)
  foreach(rb_file IN LISTS RB_TRAFFIC_SRCS RB_BLUETOOTH_SRCS ITEMS "RB/RB_LicenseKeygen_private.c")
    if(NOT EXISTS "${RB_COMMERCIAL_DIR}/${rb_file}")
      message(FATAL_ERROR "RB_COMMERCIAL_DIR: ${RB_COMMERCIAL_DIR}/${rb_file} is missing")
    endif()
  endforeach()
  list(TRANSFORM RB_TRAFFIC_SRCS PREPEND "${RB_COMMERCIAL_DIR}/")
  list(TRANSFORM RB_BLUETOOTH_SRCS PREPEND "${RB_COMMERCIAL_DIR}/")
  message(STATUS "RB commercial sources: ${RB_COMMERCIAL_DIR}")
endif()
