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

# The *-USBHOST images (BuildMachine-2.0.* passes it, with a build folder of their own): a knob on the
# USB port. The driver is a component of these images only
if(RB_USB_HOST)
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_SOURCE_DIR}/sdkconfig.defaults.usbhost")
  list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_SOURCE_DIR}/usbhost")
endif()


include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# A lock file holds one chip and one set of components: keep the ESP32-P4's and the USB host's apart
# from the dependencies.lock of the others
if(IDF_TARGET STREQUAL "esp32p4" OR RB_USB_HOST)
  idf_build_set_property(DEPENDENCIES_LOCK "${CMAKE_BINARY_DIR}/dependencies.lock")
endif()
project(rb_project)