cmake_minimum_required(VERSION 3.16)

#Here we manage sdk configs with a shared configuration and one specific per target.
set(SDKCONFIG_DEFAULTS
  "${CMAKE_SOURCE_DIR}/sdkconfig.defaults"
)

if(IDF_TARGET STREQUAL "esp32s3")
  list(APPEND SDKCONFIG_DEFAULTS
    "${CMAKE_SOURCE_DIR}/sdkconfig.defaults.esp32s3")
elseif(IDF_TARGET STREQUAL "esp32p4")
  list(APPEND SDKCONFIG_DEFAULTS
    "${CMAKE_SOURCE_DIR}/sdkconfig.defaults.esp32p4")
endif()


include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# A lock file holds one chip: keep the ESP32-P4's apart from the ESP32-S3's dependencies.lock
if(IDF_TARGET STREQUAL "esp32p4")
  idf_build_set_property(DEPENDENCIES_LOCK "${CMAKE_BINARY_DIR}/dependencies.lock")
endif()
project(rb_project)