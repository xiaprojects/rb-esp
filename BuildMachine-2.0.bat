@echo off
rem BuildMachine.bat - refactored: parameterized builds via :build subroutine

rem Get version from git tags; fall back to date if git not available
for /f "delims=" %%i in ('git describe --tags') do set VERSION=%%i
if "%VERSION%"=="" (
  for /f "tokens=1-4 delims=/ " %%a in ('date /t') do set VERSION=%%a-%%b-%%c
)

rem A release is N.N.N with one digit in each part: RB-01 compares 1.7.4 as 174
echo %VERSION%| findstr /r /x "[0-9][0-9]*\.[0-9][0-9]*\.[0-9][0-9]*" >nul || goto :version_ok
echo %VERSION%| findstr /r /x "[0-9]\.[0-9]\.[0-9]" >nul && goto :version_ok
echo [ERROR] Release %VERSION%: each part must be one digit, 0 to 9, because RB-01 compares 1.7.4 as 174. After x.y.9 comes x.(y+1).0
exit /b 1
:version_ok

set "OUTDIR=build\RB-%VERSION%"
if not exist "%OUTDIR%" md "%OUTDIR%"

goto :main

:build
setlocal
set "TEMPLATE=%~1"
set "SOURCE_PREFIX=%~2"
set "OUT_PREFIX=%~3"
set "IDF_MODE=%~4"
set "PIXEL_CLOCK=%~5"
REM Compute expected output path early; skip build if it already exists
if defined PIXEL_CLOCK (
  set "OUTDIR=build\RB-%VERSION%\pixelclock-%PIXEL_CLOCK%"
) else (
  set "OUTDIR=build\RB-%VERSION%"
)
set "OUTFILE=%OUTDIR%\%OUT_PREFIX%%VERSION%-%TEMPLATE%.bin"
if exist "%OUTFILE%" (
  echo [INFO] Skipping %TEMPLATE% build; output already exists: "%OUTFILE%"
  endlocal & goto :eof
)

set "SOURCE=%SOURCE_PREFIX%%TEMPLATE%.h"
if not exist "%SOURCE%" (
  echo [WARN] Template not found: "%SOURCE%"
  endlocal & goto :eof
)

rem Templates ending in P4 are for the ESP32-P4: own build folder and sdkconfig
set "CHIP=esp32s3"
set "BUILD_DIR=build"
set "BOOTLOADER_OFFSET=0x0000"
set "FLASH_SIZE=16MB"
set "IDF_ARGS=-DJOINED_DISCORD=1"
if /I "%TEMPLATE:~-2%"=="P4" (
  set "CHIP=esp32p4"
  set "BUILD_DIR=build\esp32p4"
  set "BOOTLOADER_OFFSET=0x2000"
  set "FLASH_SIZE=32MB"
  set "IDF_TARGET=esp32p4"
  set "IDF_ARGS=-B build/esp32p4 -DIDF_TARGET=esp32p4 -DSDKCONFIG=build/esp32p4/sdkconfig -DJOINED_DISCORD=1"
  set "IDF_MODE=bootloader partition-table %IDF_MODE%"
)
rem Templates ending in USBHOST: a knob plugged into the USB port, with no console on it
if /I "%TEMPLATE:~-7%"=="USBHOST" (
  set "BUILD_DIR=build\usbhost"
  set "IDF_TARGET=esp32s3"
  set "IDF_ARGS=-B build/usbhost -DIDF_TARGET=esp32s3 -DSDKCONFIG=build/usbhost/sdkconfig -DRB_USB_HOST=1 -DJOINED_DISCORD=1"
  set "IDF_MODE=bootloader partition-table %IDF_MODE%"
)

copy /Y "%SOURCE%" "main\RB\BuildMachine.h" >nul
echo #define RB_VERSION "%VERSION%" >> "main\RB\BuildMachine.h"
rem What the device says it is, $RBDSP field 18: the file name without the version
set "IMAGE_NAME=%OUT_PREFIX%%TEMPLATE%"
if defined PIXEL_CLOCK set "IMAGE_NAME=%IMAGE_NAME%-%PIXEL_CLOCK%MHz"
echo #define RB_IMAGE_NAME "%IMAGE_NAME%" >> "main\RB\BuildMachine.h"
if defined PIXEL_CLOCK (
  echo #define EXAMPLE_LCD_PIXEL_CLOCK_MHZ %PIXEL_CLOCK% >> "main\RB\BuildMachine.h"
)
if defined PIXEL_CLOCK (
  echo [INFO] Running idf.py %IDF_ARGS% %IDF_MODE% for %TEMPLATE% (PIXEL_CLOCK=%PIXEL_CLOCK%)
) else (
  echo [INFO] Running idf.py %IDF_ARGS% %IDF_MODE% for %TEMPLATE%
)
idf.py %IDF_ARGS% %IDF_MODE%
if errorlevel 1 (
  echo [ERROR] idf.py failed for %TEMPLATE%
  endlocal & goto :eof
)
if defined PIXEL_CLOCK (
  set "OUTDIR=build\RB-%VERSION%\pixelclock-%PIXEL_CLOCK%"
) else (
  set "OUTDIR=build\RB-%VERSION%"
)
if not exist "%OUTDIR%" md "%OUTDIR%"
set "OUTFILE=%OUTDIR%\%OUT_PREFIX%%VERSION%-%TEMPLATE%.bin"
esptool --chip %CHIP% merge_bin -o "%OUTFILE%" --flash_mode dio --flash_freq 80m --flash_size %FLASH_SIZE% ^
  %BOOTLOADER_OFFSET% .\%BUILD_DIR%\bootloader\bootloader.bin 0x8000 .\%BUILD_DIR%\partition_table\partition-table.bin 0x10000 .\%BUILD_DIR%\rb_project.bin
if exist ".\%BUILD_DIR%\rb_project.bin" del /Q ".\%BUILD_DIR%\rb_project.bin"

rem Verify the output file was created and is non-zero; stop on failure
if not exist "%OUTFILE%" (
  echo [ERROR] Output file not created: "%OUTFILE%"
  endlocal & exit /b 1
)
for %%I in ("%OUTFILE%") do set "OUTFILE_SIZE=%%~zI"
if "%OUTFILE_SIZE%"=="0" (
  echo [ERROR] Output file has zero size: "%OUTFILE%"
  endlocal & exit /b 1
)

endlocal
goto :eof

:main
rem Calls (parameter order: TEMPLATE, SOURCE_PREFIX, OUT_PREFIX, IDF_MODE, PIXEL_CLOCK)
for %%P in (18 19 20) do (
  echo [INFO] ===== Building for pixel clock %%P =====
  call :build DIAG-TOUCH-DEBUG-2.8 "main\RB\BuildMachine-Template-" "" app %%P
  call :build DIAG-TOUCH-DEBUG-2.1 "main\RB\BuildMachine-Template-" "" app %%P

  call :build TOUCH-30hz-BT-2.8 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app %%P
  call :build TOUCH-30hz-BT-2.1 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app %%P

  call :build TOUCH-30hz-USB-2.8 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app %%P
  call :build TOUCH-30hz-USB-2.1 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app %%P

  call :build TOUCH-30hz-TRAFFIC-WIRED-USB-2.1 "main\RB\BuildMachine-Template-RB-05-" "RB-05-" app %%P
  call :build TOUCH-30hz-TRAFFIC-WIRED-USB-2.8 "main\RB\BuildMachine-Template-RB-05-" "RB-05-" app %%P

  call :build TOUCH-30hz-LIGHT-2.1 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build TOUCH-30hz-LIGHT-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P

  rem Standalone compass: the TRK screen with MAG and GYRO, no GPS
  call :build NONTOUCH-30hz-MAG-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build TOUCH-30hz-MAG-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P

  call :build NONTOUCH-30hz-GPS-2.8-AAT "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build NONTOUCH-30hz-GPS-2.8-ALD "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build NONTOUCH-30hz-GPS-2.8-GMT "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build NONTOUCH-30hz-GPS-2.8-MAP "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build NONTOUCH-30hz-GPS-2.8-SPD "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build NONTOUCH-30hz-GPS-2.8-TRK "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build NONTOUCH-30hz-GPS-2.8-TRN "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P

  call :build NONTOUCH-30hz-GPSDIAG-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build TOUCH-30hz-GPSDIAG-2.1 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build TOUCH-30hz-GPSDIAG-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P

  call :build NONTOUCH-30hz-TRAFFICDIAG-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app %%P
  call :build TOUCH-30hz-TRAFFICDIAG-2.1 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app %%P
  call :build TOUCH-30hz-TRAFFICDIAG-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app %%P

  call :build NONTOUCH-30hz-TRAFFIC-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app %%P
  call :build TOUCH-30hz-TRAFFIC-2.1 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app %%P
  call :build TOUCH-30hz-TRAFFIC-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app %%P

  call :build NONTOUCH-30hz-EMS-USB-2.8 "main\RB\BuildMachine-Template-RB-04-" "RB-04-" app %%P
  call :build TOUCH-30hz-EMS-USB-2.1 "main\RB\BuildMachine-Template-RB-04-" "RB-04-" app %%P
  call :build TOUCH-30hz-EMS-USB-2.8 "main\RB\BuildMachine-Template-RB-04-" "RB-04-" app %%P

  call :build NONTOUCH-30hz-GPS-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build NONTOUCH-30hz-GPS-2.8-USBHOST "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build TOUCH-30hz-GPS-2.1 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build TOUCH-30hz-GPS-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P

  call :build TOUCH-30hz-USB-2.1 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build TOUCH-30hz-USB-2.8 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P

  call :build TOUCH-30hz-USB-2.1 "main\RB\BuildMachine-Template-RB-09-" "RB-09-" app %%P
  call :build TOUCH-30hz-USB-2.8 "main\RB\BuildMachine-Template-RB-09-" "RB-09-" app %%P

  rem 4in ESP32-S3-Touch-LCD-4 (RB_02_DISPLAY_40): RGB panel, so it follows the pixel clock.
  rem Touch only, and no UART templates: GPIO43/44 go to the RS485 transceiver on this board.
  call :build DIAG-TOUCH-DEBUG-4.0 "main\RB\BuildMachine-Template-" "" app %%P
  call :build TOUCH-30hz-USB-4.0 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app %%P
  call :build TOUCH-30hz-TRAFFIC-WIRED-USB-4.0 "main\RB\BuildMachine-Template-RB-05-" "RB-05-" app %%P
  call :build TOUCH-30hz-TRAFFICDIAG-4.0 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app %%P
  call :build TOUCH-30hz-TRAFFIC-4.0 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app %%P
  call :build TOUCH-30hz-EMS-USB-4.0 "main\RB\BuildMachine-Template-RB-04-" "RB-04-" app %%P
  call :build TOUCH-30hz-USB-4.0 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app %%P
  call :build TOUCH-30hz-USB-4.0 "main\RB\BuildMachine-Template-RB-09-" "RB-09-" app %%P
)

rem 1.75" AMOLED (RB_02_DISPLAY_17): QSPI panel with its own clock, so no pixel clock;
rem built once into build\RB-<version>\. Touch only; one per touch variant above.
echo [INFO] ===== Building for 1.75in AMOLED (no pixel clock) =====
call :build DIAG-TOUCH-DEBUG-1.7 "main\RB\BuildMachine-Template-" "" app
call :build TOUCH-30hz-BT-1.7 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app
call :build TOUCH-30hz-USB-1.7 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app
call :build TOUCH-30hz-TRAFFIC-WIRED-USB-1.7 "main\RB\BuildMachine-Template-RB-05-" "RB-05-" app
call :build TOUCH-30hz-LIGHT-1.7 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app
call :build TOUCH-30hz-GPSDIAG-1.7 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app
call :build TOUCH-30hz-TRAFFICDIAG-1.7 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app
call :build TOUCH-30hz-TRAFFIC-1.7 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app
call :build TOUCH-30hz-EMS-USB-1.7 "main\RB\BuildMachine-Template-RB-04-" "RB-04-" app
call :build TOUCH-30hz-GPS-1.7 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app
call :build TOUCH-30hz-USB-1.7 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app
call :build TOUCH-30hz-USB-1.7 "main\RB\BuildMachine-Template-RB-09-" "RB-09-" app

rem 1.46" LCD (RB_02_DISPLAY_146): QSPI panel with its own clock, so built once as the 1.75in.
echo [INFO] ===== Building for 1.46in LCD (no pixel clock) =====
call :build DIAG-TOUCH-DEBUG-1.46 "main\RB\BuildMachine-Template-" "" app
call :build TOUCH-30hz-USB-1.46 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app

rem 3.5in ESP32-S3-Touch-LCD-3.5 (RB_02_DISPLAY_35): SPI panel with its own clock,
rem so built once as the 1.75in. Touch only; the same variants.
echo [INFO] ===== Building for 3.5in LCD (no pixel clock) =====
call :build DIAG-TOUCH-DEBUG-3.5 "main\RB\BuildMachine-Template-" "" app
call :build TOUCH-30hz-BT-3.5 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app
call :build TOUCH-30hz-USB-3.5 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app
call :build TOUCH-30hz-TRAFFIC-WIRED-USB-3.5 "main\RB\BuildMachine-Template-RB-05-" "RB-05-" app
call :build TOUCH-30hz-LIGHT-3.5 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app
call :build TOUCH-30hz-GPSDIAG-3.5 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app
call :build TOUCH-30hz-TRAFFICDIAG-3.5 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app
call :build TOUCH-30hz-TRAFFIC-3.5 "main\RB\BuildMachine-Template-RB-02-" "RB-05-" app
call :build TOUCH-30hz-EMS-USB-3.5 "main\RB\BuildMachine-Template-RB-04-" "RB-04-" app
call :build TOUCH-30hz-GPS-3.5 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app
call :build TOUCH-30hz-USB-3.5 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app
call :build TOUCH-30hz-USB-3.5 "main\RB\BuildMachine-Template-RB-09-" "RB-09-" app

rem 4in 720x720 on an ESP32-P4 (RB_02_DISPLAY_40P4): ESP32-P4-WIFI6-Touch-LCD-4B and
rem ESP32-P4-86-Panel-ETH-2RO. No pixel clock; chip revisions 1.x only.
echo [INFO] ===== Building for 4in ESP32-P4 (no pixel clock) =====
rem Only the variants fed over USB: the ESP32-P4 has no Bluetooth of its own (BT, TRAFFIC and
rem TRAFFICDIAG), and the UART pins are the SD card here (GPS, GPSDIAG and LIGHT).
call :build DIAG-TOUCH-DEBUG-4.0P4 "main\RB\BuildMachine-Template-" "" app
call :build TOUCH-30hz-USB-4.0P4 "main\RB\BuildMachine-Template-RB-07-" "RB-07-" app
call :build TOUCH-30hz-TRAFFIC-WIRED-USB-4.0P4 "main\RB\BuildMachine-Template-RB-05-" "RB-05-" app
call :build TOUCH-30hz-EMS-USB-4.0P4 "main\RB\BuildMachine-Template-RB-04-" "RB-04-" app
call :build TOUCH-30hz-USB-4.0P4 "main\RB\BuildMachine-Template-RB-02-" "RB-02-" app
call :build TOUCH-30hz-USB-4.0P4 "main\RB\BuildMachine-Template-RB-09-" "RB-09-" app

echo All builds completed.
exit /b 0
