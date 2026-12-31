# RB_TRAFFIC_SRCS and RB_BLUETOOTH_SRCS: the public stubs, or the closed sources
include("${CMAKE_CURRENT_LIST_DIR}/RBCommercial.cmake")

idf_component_register(
                        SRCS  "main.c" 
                              "EXIO/TCA9554PWR.c"
                              "LCD_Driver/ST7701S.c" 
                              "Touch_Driver/Touch_Driver.c"
                              "Touch_Driver/esp_lcd_touch/esp_lcd_touch.c" 
                              "LVGL_Driver/LVGL_Driver.c"
                              "LVGL_Driver/RB_PanelScale.c"
                              "I2C_Driver/I2C_Driver.c"
                              "PCF85063/PCF85063.c"
                              "QMI8658/QMI8658.c"
                              "SD_Card/SD_MMC.c"
                              "RB/RB02.c"
                              "RB/RB02_Checklist.c"
                              "RB/RB02_Config.c"
                              "RB/RB02_GPSMap.c"
                              "RB/RB02_AAttitude.c"
                              "RB/RB02_Altimeter.c"
                              "RB/RB02_Gyro.c"
                              "RB/RB02_GpsRate.c"
                              "RB/RB02_GPSDiag.c"
                              "RB/RB02_RBDia.c"
                              "RB/RB02_Setup.c"
                              "RB/RB02_Console.c"
                              "RB/RB02_GUIHelpers.c"
                              "RB/RB02_Compass.c"
                              "RB/RB02_CompassStore.c"
                              "RB/RB02_CompassService.c"
                              "RB/RB02_CompassSetup.c"
                              "RB/RB02_HeadingSource.c"
                              "Magnetometer/RB_MagRegistry.c"
                              "Magnetometer/RB_MagBus_ESP.c"
                              "Magnetometer/mag_mmc5883ma.c"
                              "Magnetometer/mag_qmc5883p.c"
                              "Magnetometer/mag_qmc5883l.c"
                              "Magnetometer/mag_hmc5883l.c"
                              "Magnetometer/mag_ak8963.c"
                              "RB/RB02_DataLogger.c"
                              "RB/RB02_Navigator.c"
                              "RB/RB02_Workflow.c"
                              "RB/RB04_EMS.c"
                              "RB/RB04_EmsBand.c"
                              "RB/RB_Cmd.c"
                              "RB/RB_CmdGroups.c"
                              "RB/RB_CmdApply.c"
                              "RB/RB_Nav.c"
                              "RB/RB_UsbHost.c"
                              "RB/RB02_SharedSettings.c"
                              "RB/Vendor.c"
                              "RB/madgwick.c"
                              "RB/RB02_AttitudeMath.c"
                              "RB/RB02_AttitudeSnapshot.c"
                              ${RB_TRAFFIC_SRCS}
                              "RB/RB09_Slave.c"
                              "RB/RB02_NavCore.c"
                              "RB/RB02_Knob.c"
                              "RB/RB02_DriverAttitude.c"
                              "RB/RB02_DriverFactory.c"
                              "Buzzer/Buzzer.c"
                              ${RB_BLUETOOTH_SRCS}
                              "BMP280/BMP280.c"
                              "BME680/BME680.c"
                              "BAT_Driver/BAT_Driver.c"
                              "AXP2101/AXP2101.c"
                              "sc16is750/sc16is750.c"
                              "MS4525DO/ms4525do_rb.c"
                              "RB/RB_License.c"

                        INCLUDE_DIRS "./EXIO"
                                     "./LCD_Driver"
                                     "./LCD_Driver/Vernon_ST7789T"
                                     "./Touch_Driver" 
                                     "./Touch_Driver/esp_lcd_touch"  
                                     "./LVGL_Driver"
                                     "./I2C_Driver"
                                     "./PCF85063"
                                     "./QMI8658"
                                     "./Magnetometer"
                                     "./SD_Card"
                                     "./RB"
                                     "./Bluetooth"
                                     "./Buzzer"
                                     "./BAT_Driver"
                                     "./BMP280"
                                     "./BME680"
                                     "./sc16is750"
                                     "./MS4525DO"
                                     "."
                        )

# RB02.h stops the build with an #error unless JOINED_DISCORD is defined, so that
# casual clones use the official releases. The build scripts and CI opt in with
#   idf.py -DJOINED_DISCORD=1 app
if(JOINED_DISCORD)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE JOINED_DISCORD=1)
endif()

if(RB_COMMERCIAL_DIR)
    target_include_directories(${COMPONENT_LIB} PRIVATE "${RB_COMMERCIAL_DIR}/RB")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE RB_COMMERCIAL_SOURCES=1)
endif()
