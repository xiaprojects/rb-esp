# Host-side unit tests for RB-Avionics firmware logic.
#
# Builds selected firmware sources from ../../main with the native compiler,
# replacing ESP-IDF / FreeRTOS / LVGL with the fakes in stubs/, and runs them
# under Unity via CTest. No ESP-IDF installation is required.
#
#   cmake -S test/host -B build/host-tests
#   cmake --build build/host-tests
#   ctest --test-dir build/host-tests --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(rb_host_tests C)

enable_testing()

# Optional AddressSanitizer + UndefinedBehaviorSanitizer build. Several of the
# defects pinned by test_known_issue_* are only visible this way:
#   cmake -S test/host -B build/host-asan -DRB_SANITIZE=ON
option(RB_SANITIZE "Build the host tests with ASan + UBSan" OFF)
if(RB_SANITIZE)
  add_compile_options(-g -fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()
# Thread sanitizer, for test_snapshot: -DRB_SANITIZE_THREAD=ON, not together with the other
option(RB_SANITIZE_THREAD "Build the host tests with TSan" OFF)
if(RB_SANITIZE_THREAD)
  add_compile_options(-g -fsanitize=thread)
  add_link_options(-fsanitize=thread)
endif()
# No critical sections: test_snapshot must fail
option(RB_TEST_NO_LOCK "Build the host tests with the critical sections turned off" OFF)
if(RB_TEST_NO_LOCK)
  add_compile_definitions(RB_TEST_NO_LOCK=1)
endif()

set(RB_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(RB_MAIN "${RB_ROOT}/main")

# The closed traffic sources, if this machine has them
include("${RB_MAIN}/RBCommercial.cmake")

if(NOT EXISTS "${RB_MAIN}/RB/BuildMachine.h")
  message(FATAL_ERROR
    "main/RB/BuildMachine.h is missing. Copy one of main/RB/BuildMachine-Template-*.h "
    "to that path (this is what the BuildMachine*.bat scripts do).")
endif()

# ---- which feature flags does the current BuildMachine.h set? ----------------
# RB02_Defines.h includes BuildMachine.h by quoted path, so a quoted include
# always resolves next to RB02_Defines.h and the host build cannot shadow it.
# The suites therefore inherit whatever feature set that generated file happens
# to carry. Parse it so a suite that cannot work is skipped with a clear
# message instead of failing to link.
file(READ "${RB_MAIN}/RB/BuildMachine.h" RB_BM_RAW)
string(REPLACE ";" "," RB_BM_RAW "${RB_BM_RAW}")
string(REPLACE "\n" ";" RB_BM_LINES "${RB_BM_RAW}")
set(RB_BM_DEFINES "")
foreach(rb_line IN LISTS RB_BM_LINES)
  if(rb_line MATCHES "^[ \t]*#define[ \t]+([A-Za-z_0-9]+)")
    list(APPEND RB_BM_DEFINES "${CMAKE_MATCH_1}")
  endif()
endforeach()

set(RB_HAS_TRAFFIC FALSE)
if("RB02_ESP_BLUETOOTH" IN_LIST RB_BM_DEFINES OR "RB_ENABLE_USB_FLARM" IN_LIST RB_BM_DEFINES)
  set(RB_HAS_TRAFFIC TRUE)
endif()
set(RB_HAS_TRK FALSE)
if("RB_ENABLE_TRK" IN_LIST RB_BM_DEFINES)
  set(RB_HAS_TRK TRUE)
endif()
message(STATUS "BuildMachine.h: traffic=${RB_HAS_TRAFFIC} RB_ENABLE_TRK=${RB_HAS_TRK}")

# ---- Unity test framework (vendored, MIT) ------------------------------------
add_library(unity STATIC unity/unity.c)
target_include_directories(unity PUBLIC unity)
target_compile_definitions(unity PUBLIC UNITY_INCLUDE_DOUBLE UNITY_OUTPUT_COLOR)

# ---- Host fakes for ESP-IDF / FreeRTOS / LVGL / drivers -----------------------
add_library(host_stubs STATIC stubs/esp_stubs.c stubs/lvgl_stubs.c)
target_include_directories(host_stubs PUBLIC stubs stubs/include "${RB_MAIN}/sc16is750")
target_compile_options(host_stubs PRIVATE -std=gnu17 -Wall -Wextra)

# ---- Flags shared by every firmware source compiled for the host --------------
# JOINED_DISCORD lifts the compile guard in main/RB/RB02.h, as the firmware
# build scripts do; RB_HOST_TEST marks a host build. The stub include dir
# must come first so that "lvgl.h", "esp_log.h", ... resolve to the fakes.
add_library(rb_host_flags INTERFACE)
target_compile_definitions(rb_host_flags INTERFACE RB_HOST_TEST=1 JOINED_DISCORD=1)
target_compile_options(rb_host_flags INTERFACE -std=gnu17 -Wall)
target_include_directories(rb_host_flags INTERFACE
  stubs/include
  "${RB_MAIN}/RB"
  "${RB_MAIN}"
  "${RB_MAIN}/sc16is750"
  "${RB_MAIN}/MS4525DO")

# rb_add_test(<name> <firmware sources...>)
#   Builds test/host/<name>.c together with the given firmware sources into
#   one executable and registers it with CTest.
function(rb_add_test name)
  add_executable(${name} ${name}.c ${ARGN})
  target_link_libraries(${name} PRIVATE unity host_stubs rb_host_flags m)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

# ---- Test suites --------------------------------------------------------------
# The names of the variants in BuildMachine-2.0.sh / .bat and the release versions they accept: no C in it
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME test_variant_names COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_variant_names.py")

rb_add_test(test_madgwick   "${RB_MAIN}/RB/madgwick.c")

# Attitude: the pure math, and the QMI8658 driver on a fake sensor behind the
# I2C functions, replaying windows of the 2026-12-12 flight
rb_add_test(test_attitude "${RB_MAIN}/RB/RB02_AttitudeMath.c" "${RB_MAIN}/RB/madgwick.c"
            "${RB_MAIN}/RB/RB02_AttitudeSnapshot.c"
            "${RB_MAIN}/QMI8658/QMI8658.c" sim/fake_qmi8658.c sim/fixture_lines.c)
target_compile_definitions(test_attitude PRIVATE RB_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(test_attitude PRIVATE sim "${RB_MAIN}/I2C_Driver" "${RB_MAIN}/QMI8658")
# The same suite on a board with the IMU mounted upside down (RB_IMU_ROTATED_180, the
# ESP32-S3-Touch-LCD-3.5): the fake sensor is turned too, so nothing may change.
add_executable(test_attitude_rotated test_attitude.c "${RB_MAIN}/RB/RB02_AttitudeMath.c" "${RB_MAIN}/RB/madgwick.c"
               "${RB_MAIN}/RB/RB02_AttitudeSnapshot.c"
            "${RB_MAIN}/QMI8658/QMI8658.c" sim/fake_qmi8658.c sim/fixture_lines.c)
target_link_libraries(test_attitude_rotated PRIVATE unity host_stubs rb_host_flags m)
target_compile_definitions(test_attitude_rotated PRIVATE RB_IMU_ROTATED_180=1 RB_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(test_attitude_rotated PRIVATE sim "${RB_MAIN}/I2C_Driver" "${RB_MAIN}/QMI8658")
add_test(NAME test_attitude_rotated COMMAND test_attitude_rotated)

# ESP32-S3-Touch-LCD-3.5: the 480x480 canvas reduced to the 320 pixel wide glass
rb_add_test(test_panelscale "${RB_MAIN}/LVGL_Driver/RB_PanelScale.c")
target_include_directories(test_panelscale PRIVATE "${RB_MAIN}/LVGL_Driver")

# ESP32-S3-Touch-LCD-1.46: a 476x476 canvas reduced to the 412x412 round glass
rb_add_test(test_panelscale76 "${RB_MAIN}/LVGL_Driver/RB_PanelScale76.c")
target_include_directories(test_panelscale76 PRIVATE "${RB_MAIN}/LVGL_Driver")
rb_add_test(test_longpress "${RB_MAIN}/PWR_Key/RB_LongPress.c")
target_include_directories(test_longpress PRIVATE "${RB_MAIN}/PWR_Key")

# RB-02 compass: the core, the TRK screen's MAG / TRK / GYR state machine, NVS,
# and the magnetometer drivers on a scripted bus (sim/fake_mag_bus.c). Pure C,
# so it builds on every BuildMachine.h. Golden and replay data: RB-01 flights of
# The test aircraft (fixtures/mag_*.csv).
rb_add_test(test_compass
            "${RB_MAIN}/RB/RB02_Compass.c"
            "${RB_MAIN}/RB/RB02_CompassStore.c"
            "${RB_MAIN}/RB/RB02_HeadingSource.c"
            "${RB_MAIN}/Magnetometer/RB_MagRegistry.c"
            "${RB_MAIN}/Magnetometer/mag_mmc5883ma.c"
            "${RB_MAIN}/Magnetometer/mag_qmc5883p.c"
            "${RB_MAIN}/Magnetometer/mag_qmc5883l.c"
            "${RB_MAIN}/Magnetometer/mag_hmc5883l.c"
            "${RB_MAIN}/Magnetometer/mag_ak8963.c"
            sim/fake_mag_bus.c)
target_compile_definitions(test_compass PRIVATE RB_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(test_compass PRIVATE sim "${RB_MAIN}/Magnetometer")
rb_add_test(test_guihelpers "${RB_MAIN}/RB/RB02_GUIHelpers.c")
rb_add_test(test_ems_parser "${RB_MAIN}/RB/RB04_NMEA_Parser.c" sim/fixture_lines.c)
target_compile_definitions(test_ems_parser PRIVATE RB_ENABLE_EMS=1 RB_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(test_ems_parser PRIVATE sim)

rb_add_test(test_ec11 "${RB_MAIN}/RB/RB02_NavCore.c")
target_compile_definitions(test_ec11 PRIVATE RB_ENABLE_NavCore=1)

# MS4525DO pitot: frame validation, power-on zero, counts -> km/h, on a scripted
# sensor behind i2c_master_read_from_device(). Pure C, every BuildMachine.h.
rb_add_test(test_ms4525do "${RB_MAIN}/MS4525DO/ms4525do_rb.c")
target_include_directories(test_ms4525do PRIVATE "${RB_MAIN}/I2C_Driver")

# BMP280 barometer on a fake I2C bus: one that stops answering is INOP
# (the data sheet's formula shifts negative values left, which gcc defines: not checked there)
if(RB_SANITIZE)
  set_source_files_properties("${RB_MAIN}/BMP280/BMP280.c" PROPERTIES COMPILE_OPTIONS "-fno-sanitize=shift")
endif()
rb_add_test(test_bmp280 "${RB_MAIN}/BMP280/BMP280.c" "${RB_MAIN}/RB/RB02_GUIHelpers.c")
target_include_directories(test_bmp280 PRIVATE "${RB_MAIN}/BMP280" "${RB_MAIN}/I2C_Driver" "${RB_MAIN}/QMI8658")

# RB-09 remote display: $RBATT / $RBAIR -> RB09_SlaveData -> the instrument
# variables. RB_ENABLE_SLAVE_DEVICE is forced, so it builds on every BuildMachine.h.
rb_add_test(test_slave "${RB_MAIN}/RB/RB09_Slave.c" "${RB_MAIN}/RB/RB02_AttitudeSnapshot.c" "${RB_MAIN}/RB/RB02_GUIHelpers.c" sim/fixture_lines.c)
target_compile_definitions(test_slave PRIVATE RB_ENABLE_SLAVE_DEVICE=1 RB_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(test_slave PRIVATE sim "${RB_MAIN}/I2C_Driver" "${RB_MAIN}/QMI8658")

# The data that passes between tasks, with a writer and a reader thread. The flags
# are forced, so it builds on every BuildMachine.h.
find_package(Threads REQUIRED)
rb_add_test(test_snapshot "${RB_MAIN}/RB/RB02_AttitudeSnapshot.c" "${RB_MAIN}/RB/RB04_NMEA_Parser.c"
            "${RB_MAIN}/RB/RB09_Slave.c" "${RB_MAIN}/RB/RB02_GUIHelpers.c")
target_compile_definitions(test_snapshot PRIVATE RB_ENABLE_SLAVE_DEVICE=1 RB_ENABLE_EMS=1)
target_include_directories(test_snapshot PRIVATE "${RB_MAIN}/I2C_Driver" "${RB_MAIN}/QMI8658")
target_link_libraries(test_snapshot PRIVATE Threads::Threads)

# $RBCMD (RBP-008): the command parser, with the limits of the engine colours. Pure C,
# in every build, so both build on every BuildMachine.h.
rb_add_test(test_cmd "${RB_MAIN}/RB/RB_Cmd.c" "${RB_MAIN}/RB/RB04_EmsBand.c" "${RB_MAIN}/RB/RB02_GUIHelpers.c")
rb_add_test(test_ems_band "${RB_MAIN}/RB/RB04_EmsBand.c")

# The RB-04 engine screen and its stored scales, drawn on the LVGL fake. The suite
# includes RB04_EMS.c and RB04_EMS_Setup.c, to look at the bars. The flag is forced.
rb_add_test(test_ems_screen "${RB_MAIN}/RB/RB04_EmsBand.c" "${RB_MAIN}/RB/RB02_GUIHelpers.c")
target_compile_definitions(test_ems_screen PRIVATE RB_ENABLE_EMS=1)

# $RBCMD obeyed: from the line on USB to the function of the button, with the real heading
# source, compass service and gyro calibration. The flags are forced; an RB-09 has no compass.
if("RB_ENABLE_SLAVE_DEVICE" IN_LIST RB_BM_DEFINES)
  message(STATUS "Skipping test_cmd_apply: main/RB/BuildMachine.h is an RB-09, which turns RB_ENABLE_MAG off.")
else()
  rb_add_test(test_cmd_apply
              "${RB_MAIN}/RB/RB_Cmd.c" "${RB_MAIN}/RB/RB04_EmsBand.c" "${RB_MAIN}/RB/RB02_GUIHelpers.c"
              "${RB_MAIN}/RB/RB02_SharedSettings.c" "${RB_MAIN}/RB/RB02_Gyro.c" "${RB_MAIN}/RB/RB02_HeadingSource.c"
              "${RB_MAIN}/RB/RB02_Compass.c" "${RB_MAIN}/RB/RB02_CompassStore.c"
              "${RB_MAIN}/RB/RB02_AttitudeSnapshot.c" "${RB_MAIN}/RB/RB02_AttitudeMath.c" "${RB_MAIN}/RB/madgwick.c"
              "${RB_MAIN}/RB/RB09_Slave.c" "${RB_MAIN}/QMI8658/QMI8658.c"
              "${RB_MAIN}/Magnetometer/RB_MagRegistry.c" "${RB_MAIN}/Magnetometer/mag_mmc5883ma.c"
              "${RB_MAIN}/Magnetometer/mag_qmc5883p.c" "${RB_MAIN}/Magnetometer/mag_qmc5883l.c"
              "${RB_MAIN}/Magnetometer/mag_hmc5883l.c" "${RB_MAIN}/Magnetometer/mag_ak8963.c"
              sim/fake_mag_bus.c sim/fake_qmi8658.c)
  target_compile_definitions(test_cmd_apply PRIVATE RB_ENABLE_TRK=1 RB_ENABLE_MAG=1 RB_ENABLE_GPS=1 RB_ENABLE_EMS=1
                             RB_HOST_SIM=1)
  target_include_directories(test_cmd_apply PRIVATE sim "${RB_MAIN}/Magnetometer" "${RB_MAIN}/I2C_Driver"
                             "${RB_MAIN}/QMI8658")

  # RB_CmdGroups.c once for each of these templates. BuildMachine.h is included by quoted path, so
  # each one is a copy of the few files it needs, with the template as its BuildMachine.h.
  function(rb_cmd_variant name template)
    set(dir "${CMAKE_CURRENT_BINARY_DIR}/gen/cmd-${name}")
    foreach(f RB_CmdGroups.c RB_CmdApply.h RB_Cmd.h RB02_Defines.h)
      configure_file("${RB_MAIN}/RB/${f}" "${dir}/${f}" COPYONLY)
    endforeach()
    configure_file("${RB_MAIN}/RB/BuildMachine-Template-${template}.h" "${dir}/BuildMachine.h" COPYONLY)
    if(name STREQUAL "off")
      file(READ "${RB_MAIN}/RB/RB02_Defines.h" defines)
      string(REPLACE "#define RB_ENABLE_CMD 1" "" defines "${defines}")
      file(WRITE "${dir}/RB02_Defines.h" "${defines}")
    endif()
    if(name STREQUAL "nogps") # no template is like this: altimeters, and no GPS
      file(READ "${dir}/BuildMachine.h" defines)
      string(REPLACE "#define RB_ENABLE_GPS 1" "" defines "${defines}")
      file(WRITE "${dir}/BuildMachine.h" "${defines}")
    endif()
    add_library(cmd_${name} OBJECT "${dir}/RB_CmdGroups.c")
    target_link_libraries(cmd_${name} PRIVATE rb_host_flags)
    target_compile_definitions(cmd_${name} PRIVATE RB_Cmd_Obeys=RB_Cmd_Obeys_${name} RB_Cmd_Groups=RB_Cmd_Groups_${name})
    target_sources(test_cmd_apply PRIVATE $<TARGET_OBJECTS:cmd_${name}>)
  endfunction()
  rb_cmd_variant(gps     RB-02-NONTOUCH-30hz-GPS-2.8)
  rb_cmd_variant(mag     RB-02-NONTOUCH-30hz-MAG-2.8)
  rb_cmd_variant(ems     RB-04-TOUCH-30hz-EMS-USB-2.8)
  rb_cmd_variant(traffic RB-02-TOUCH-30hz-TRAFFIC-2.8)
  rb_cmd_variant(slave   RB-09-TOUCH-30hz-USB-2.8)
  rb_cmd_variant(usb     RB-02-TOUCH-30hz-USB-2.8)
  rb_cmd_variant(usb40   RB-02-TOUCH-30hz-USB-4.0)
  rb_cmd_variant(light   RB-02-TOUCH-30hz-LIGHT-2.8)
  rb_cmd_variant(nogps   RB-02-NONTOUCH-30hz-GPS-2.8)
  rb_cmd_variant(off     RB-02-NONTOUCH-30hz-GPS-2.8)
endif()

# RBP-015: the knob's keys, from a line or from the bytes of the GPS port, and what each one does
rb_add_test(test_nav "${RB_MAIN}/RB/RB_Nav.c")
target_compile_definitions(test_nav PRIVATE RB_ENABLE_NAV=1)

# RBP-015: the knob on the USB port of an image that is the host, with Espressif's driver faked.
# The test includes RB_UsbHost.c with the flag set, so it builds on every BuildMachine.h.
rb_add_test(test_usbhost "${RB_MAIN}/RB/RB_Nav.c")

# The console's $RBDIA parser and store, without the screen. The flag is forced, so it
# builds on every BuildMachine.h.
rb_add_test(test_rbdia "${RB_MAIN}/RB/RB02_RBDia.c")
target_compile_definitions(test_rbdia PRIVATE RB_ENABLE_CONSOLE=1)

# GPS: the $GPRMC / $GPGGA scanners and NMEA_ParseBuffer() live in RB02.c, the
# application core, which cannot be compiled on the host without faking most
# of LVGL. Moving them to their own file would rewrite blame on code under
# active work, so cut that section out of RB02.c at configure time and compile
# only the slice. Editing RB02.c re-runs this; the #line directive keeps
# compiler and sanitizer reports pointing at RB02.c itself.
get_filename_component(RB_RB02_C "${RB_MAIN}/RB/RB02.c" REALPATH)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${RB_RB02_C}")
file(READ "${RB_RB02_C}" rb02_src)

# From the `#ifdef RB_ENABLE_GPS` that opens nmea_GGA_UpdatedValueFor() ...
string(FIND "${rb02_src}" "void nmea_GGA_UpdatedValueFor(" rb02_fn)
if(rb02_fn EQUAL -1)
  message(FATAL_ERROR "test_gps: nmea_GGA_UpdatedValueFor() not found in RB02.c; update the slice markers")
endif()
string(SUBSTRING "${rb02_src}" 0 ${rb02_fn} rb02_head)
string(FIND "${rb02_head}" "#ifdef RB_ENABLE_GPS" rb02_begin REVERSE)
string(SUBSTRING "${rb02_head}" ${rb02_begin} -1 rb02_gap)
if(rb02_begin EQUAL -1 OR NOT rb02_gap MATCHES "^#ifdef RB_ENABLE_GPS[ \t\r\n]*$")
  message(FATAL_ERROR "test_gps: expected `#ifdef RB_ENABLE_GPS` right before nmea_GGA_UpdatedValueFor() in RB02.c")
endif()

# ... to the `#endif` that closes the NMEA_ParseBuffer() definition.
string(SUBSTRING "${rb02_src}" ${rb02_fn} -1 rb02_tail)
string(REGEX MATCH "void NMEA_ParseBuffer\\([^)]*\\)[ \t\r]*\n{" rb02_def "${rb02_tail}")
string(FIND "${rb02_tail}" "${rb02_def}" rb02_def_at)
if(NOT rb02_def OR rb02_def_at EQUAL -1)
  message(FATAL_ERROR "test_gps: NMEA_ParseBuffer() definition not found in RB02.c")
endif()
string(SUBSTRING "${rb02_tail}" ${rb02_def_at} -1 rb02_body)
string(FIND "${rb02_body}" "\n}" rb02_close)
string(SUBSTRING "${rb02_body}" ${rb02_close} -1 rb02_after)
if(rb02_close EQUAL -1 OR NOT rb02_after MATCHES "^\n}[ \t\r]*\n#endif")
  message(FATAL_ERROR "test_gps: expected `#endif` right after the NMEA_ParseBuffer() body in RB02.c")
endif()
string(FIND "${rb02_after}" "#endif" rb02_endif)
math(EXPR rb02_len "${rb02_fn} + ${rb02_def_at} + ${rb02_close} + ${rb02_endif} + 6 - ${rb02_begin}")
string(SUBSTRING "${rb02_src}" ${rb02_begin} ${rb02_len} rb02_slice)

string(SUBSTRING "${rb02_src}" 0 ${rb02_begin} rb02_before)
string(REGEX MATCHALL "\n" rb02_nl "${rb02_before}")
list(LENGTH rb02_nl rb02_line)
math(EXPR rb02_line "${rb02_line} + 1")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/gen/rb02_gps_slice.inc.tmp"
  "#line ${rb02_line} \"${RB_RB02_C}\"\n${rb02_slice}\n")
configure_file("${CMAKE_CURRENT_BINARY_DIR}/gen/rb02_gps_slice.inc.tmp"
               "${CMAKE_CURRENT_BINARY_DIR}/gen/rb02_gps_slice.inc" COPYONLY)
message(STATUS "test_gps: RB02.c GPS slice starts at line ${rb02_line}")

rb_add_test(test_gps "${RB_MAIN}/RB/RB02_GpsRate.c" "${RB_MAIN}/RB/RB02_GUIHelpers.c" "${RB_MAIN}/RB/RB02_RBDia.c" "${RB_MAIN}/RB/RB_Nav.c" sim/fixture_lines.c)
target_compile_definitions(test_gps PRIVATE RB_ENABLE_NAV=1 RB_ENABLE_GPS=1 RB_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(test_gps PRIVATE sim "${CMAKE_CURRENT_BINARY_DIR}/gen")

# The time limit of the GPS for the attitude: the figures of certification/gps-attitude-limit.md (#186)
rb_add_test(test_gps_limit "${RB_MAIN}/RB/RB02_GpsRate.c" "${RB_MAIN}/RB/RB02_AttitudeMath.c" "${RB_MAIN}/RB/madgwick.c"
  "${RB_MAIN}/RB/RB02_AttitudeSnapshot.c" "${RB_MAIN}/QMI8658/QMI8658.c" sim/fake_qmi8658.c
  "${RB_MAIN}/RB/RB02_GUIHelpers.c" "${RB_MAIN}/RB/RB02_RBDia.c" "${RB_MAIN}/RB/RB_Nav.c")
target_compile_definitions(test_gps_limit PRIVATE RB_ENABLE_NAV=1 RB_ENABLE_GPS=1)
target_include_directories(test_gps_limit PRIVATE sim "${RB_MAIN}/I2C_Driver" "${RB_MAIN}/QMI8658"
  "${CMAKE_CURRENT_BINARY_DIR}/gen")

# Traffic integration: FLARM / ADS-B sentences -> parser -> store -> screens.
# Driven by the fixtures in fixtures/ via the transport simulator in sim/.
#
# Needs a traffic-capable BuildMachine.h: RB02_ESP_BLUETOOTH or
# RB_ENABLE_USB_FLARM is what defines RB05_Flarm_SERIAL, and without it the
# whole traffic module compiles to nothing. RB_ENABLE_TRK must be off, because
# it makes RB05_Radar.c reach for singletonConfig()->ui.Gyro, pulling the NVS
# stack into a screen test.
if(NOT RB_COMMERCIAL_DIR)
  message(STATUS
    "Skipping test_traffic: this repository has only stubs of the traffic sources "
    "(see main/RBCommercial.cmake).")
elseif(NOT RB_HAS_TRAFFIC)
  message(STATUS
    "Skipping test_traffic: main/RB/BuildMachine.h defines neither "
    "RB02_ESP_BLUETOOTH nor RB_ENABLE_USB_FLARM, so the traffic module is "
    "compiled out. Use a TRAFFIC template (see .claude/skills/firmware-build).")
elseif(RB_HAS_TRK)
  message(STATUS
    "Skipping test_traffic: main/RB/BuildMachine.h defines RB_ENABLE_TRK, which "
    "makes RB05_Radar.c depend on singletonConfig(). Use a TRAFFIC template.")
else()
  rb_add_test(test_traffic
    sim/traffic_replay.c
    sim/fixture_lines.c
    ${RB_TRAFFIC_SRCS}
    "${RB_MAIN}/RB/RB02_GUIHelpers.c")
  target_include_directories(test_traffic PRIVATE sim "${RB_MAIN}/I2C_Driver" "${RB_MAIN}/QMI8658")
  # Absolute fixture paths, so the binary also runs standalone from anywhere.
  target_compile_definitions(test_traffic PRIVATE RB_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
endif()
