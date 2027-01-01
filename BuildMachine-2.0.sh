#!/usr/bin/env bash
# BuildMachine-2.0.sh - bash port of BuildMachine-2.0.bat
#
# Builds every distribution firmware variant for each LCD pixel clock and
# merges bootloader, partition table and app into one flashable image:
#   build/RB-<version>/pixelclock-<MHz>/<prefix><version>-<template>.bin
# Panels without a pixel clock go straight into build/RB-<version>/. Templates
# ending in P4 are for the ESP32-P4: built in build/esp32p4 with an sdkconfig of
# their own, so the ESP32-S3 build and sdkconfig are left alone. The same for
# templates ending in USBHOST, in build/usbhost: a knob plugged into the USB port,
# with no console on it.
#
# The image name, RB_IMAGE_NAME, is <prefix><template>[-<MHz>MHz]. Devices send it in
# $RBDSP and updates are found by it: never rename a released variant.
#
# Usage: ./BuildMachine-2.0.sh [PATTERN...]
#   PATTERN       optional shell globs; only variants whose <prefix><template>
#                 matches one of them are built, e.g. "RB-07-*" or "*EMS*"
# Environment:
#   PIXEL_CLOCKS  pixel clocks in MHz to build for (default "18 19 20")
#   ESPTOOL       esptool command (default: esptool, else esptool.py)
#   RB_COMMERCIAL_DIR  the private rb-esp-commercial repository (default: the one
#                 beside this repository, if there), or OFF for the public stubs.
#                 Images with the stubs go into build/RB-<version>-public/
#   LIST_ONLY     if set, print the <prefix><template> of each variant that
#                 would be built, one per line on stdout, and build nothing;
#                 needs no ESP-IDF (CI uses it to plan its jobs)
#
# Run it from a shell where ESP-IDF is activated (export.sh, or EIM's
# activate_idf_*.sh); with only IDF_PATH set, $IDF_PATH/export.sh is sourced
# here. Images that already exist are skipped;
# delete them to force a rebuild. main/RB/BuildMachine.h is restored on exit.
# A missing template is an error, not a skip.

cd "$(dirname "$0")" || exit 1

LIST_ONLY=${LIST_ONLY:-}
if [ -n "$LIST_ONLY" ]; then
  # stdout carries only the variant names; all logging goes to stderr
  exec 3>&1 1>&2
elif ! command -v idf.py >/dev/null 2>&1; then
  if [ -n "${IDF_PYTHON_ENV_PATH:-}" ] && [ -x "$IDF_PYTHON_ENV_PATH/bin/python" ] && [ -f "${IDF_PATH:-}/tools/idf.py" ]; then
    # EIM's activate_idf_*.sh defines idf.py as a shell function, which
    # scripts do not inherit
    idf.py() { "$IDF_PYTHON_ENV_PATH/bin/python" "$IDF_PATH/tools/idf.py" "$@"; }
  elif [ -f "${IDF_PATH:-}/export.sh" ]; then
    . "$IDF_PATH/export.sh" >/dev/null || exit 1
  fi
fi
if [ -z "$LIST_ONLY" ] && ! command -v idf.py >/dev/null 2>&1; then
  echo "[ERROR] idf.py not found; activate ESP-IDF (export.sh or activate_idf_*.sh) first" >&2
  exit 1
fi

set -uo pipefail

if [ -z "${ESPTOOL:-}" ]; then
  if command -v esptool >/dev/null 2>&1; then ESPTOOL=esptool; else ESPTOOL=esptool.py; fi
fi
PIXEL_CLOCKS=${PIXEL_CLOCKS:-18 19 20}
PATTERNS=("$@")
FAILED=()

# Get version from git tags; fall back to date if git not available
VERSION=$(git describe --tags 2>/dev/null)
[ -n "$VERSION" ] || VERSION=$(date +%Y-%m-%d)

# A release is N.N.N with one digit in each part: RB-01 compares 1.7.4 as 174
if [ -z "$LIST_ONLY" ] && [[ $VERSION =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] && ! [[ $VERSION =~ ^[0-9]\.[0-9]\.[0-9]$ ]]; then
  echo "[ERROR] Release $VERSION: each part must be one digit, 0 to 9, because RB-01 compares 1.7.4 as 174. After x.y.9 comes x.(y+1).0" >&2
  exit 1
fi

# Closed sources or public stubs: the same choice as main/RBCommercial.cmake, passed on
# explicitly so that a value cached in build/ cannot win. The images are kept apart:
# an image with the stubs must never be taken for a release one, nor skip its build.
COMMERCIAL=${RB_COMMERCIAL_DIR:-}
if [ -z "$COMMERCIAL" ] && [ -f ../rb-esp-commercial/RB/RB05_FlarmParser.c ]; then
  COMMERCIAL=../rb-esp-commercial
fi
if [ -z "$COMMERCIAL" ] || [ "$COMMERCIAL" = OFF ]; then
  COMMERCIAL=OFF
  OUTROOT="build/RB-$VERSION-public"
  echo "[WARN] No commercial sources: traffic is a stub and the licence mask is zero. NOT for release."
else
  COMMERCIAL=$(cd "$COMMERCIAL" && pwd) || exit 1
  OUTROOT="build/RB-$VERSION"
  echo "[INFO] Commercial sources: $COMMERCIAL"
fi

# Every build overwrites the header; put the developer's copy back afterwards.
# Plain cp (not -p) so the restored file is newer than the last build's objects.
HEADER=main/RB/BuildMachine.h
if [ -z "$LIST_ONLY" ]; then
  HEADER_BACKUP=$(mktemp) || exit 1
  cp "$HEADER" "$HEADER_BACKUP" || exit 1
  trap 'cp "$HEADER_BACKUP" "$HEADER"; rm -f "$HEADER_BACKUP"' EXIT
fi
trap 'exit 130' INT
trap 'exit 143' TERM

selected() {
  local p
  [ ${#PATTERNS[@]} -eq 0 ] && return 0
  for p in "${PATTERNS[@]}"; do
    [[ $1 == $p ]] && return 0
  done
  return 1
}

# Parameter order: TEMPLATE, SOURCE_PREFIX, OUT_PREFIX, IDF_MODE, PIXEL_CLOCK
build() {
  local TEMPLATE=$1 SOURCE_PREFIX=$2 OUT_PREFIX=$3 IDF_MODE=$4 PIXEL_CLOCK=${5:-}
  local OUTDIR="$OUTROOT" OUTFILE SOURCE
  # What the device says it is, $RBDSP field 18: the file name without the version
  local IMAGE_NAME="$OUT_PREFIX$TEMPLATE${PIXEL_CLOCK:+-${PIXEL_CLOCK}MHz}"
  local CHIP=esp32s3 BUILD_DIR=build BOOTLOADER_OFFSET=0x0000 FLASH_SIZE=16MB
  # JOINED_DISCORD lifts the compile guard in main/RB/RB02.h (see main/CMakeLists.txt)
  local IDF_ARGS=(-DJOINED_DISCORD=1 "-DRB_COMMERCIAL_DIR=$COMMERCIAL")

  selected "$OUT_PREFIX$TEMPLATE" || return 0

  # Compute expected output path early; skip build if it already exists
  [ -n "$PIXEL_CLOCK" ] && OUTDIR="$OUTDIR/pixelclock-$PIXEL_CLOCK"
  OUTFILE="$OUTDIR/$OUT_PREFIX$VERSION-$TEMPLATE.bin"
  if [ -e "$OUTFILE" ]; then
    echo "[INFO] Skipping $TEMPLATE build; output already exists: \"$OUTFILE\""
    return 0
  fi

  SOURCE="$SOURCE_PREFIX$TEMPLATE.h"
  if [ ! -f "$SOURCE" ]; then
    echo "[ERROR] Template not found: \"$SOURCE\""
    FAILED+=("$OUTFILE")
    return 1
  fi

  if [ -n "$LIST_ONLY" ]; then
    echo "$OUT_PREFIX$TEMPLATE" >&3
    return 0
  fi

  if [[ $TEMPLATE == *P4 ]]; then
    CHIP=esp32p4 BUILD_DIR=build/esp32p4 BOOTLOADER_OFFSET=0x2000 FLASH_SIZE=32MB
    IDF_ARGS+=(-B "$BUILD_DIR" -DIDF_TARGET=esp32p4 -DSDKCONFIG="$PWD/$BUILD_DIR/sdkconfig")
    # Generated from the defaults: make it again when they change
    if [ sdkconfig.defaults -nt "$BUILD_DIR/sdkconfig" ] || [ sdkconfig.defaults.esp32p4 -nt "$BUILD_DIR/sdkconfig" ]; then
      rm -f "$BUILD_DIR/sdkconfig"
    fi
  elif [[ $TEMPLATE == *-USBHOST ]]; then
    BUILD_DIR=build/usbhost
    IDF_ARGS+=(-B "$BUILD_DIR" -DIDF_TARGET=esp32s3 -DSDKCONFIG="$PWD/$BUILD_DIR/sdkconfig" -DRB_USB_HOST=1)
    if [ sdkconfig.defaults -nt "$BUILD_DIR/sdkconfig" ] || [ sdkconfig.defaults.esp32s3 -nt "$BUILD_DIR/sdkconfig" ] ||
       [ sdkconfig.defaults.usbhost -nt "$BUILD_DIR/sdkconfig" ]; then
      rm -f "$BUILD_DIR/sdkconfig"
    fi
  fi

  cp "$SOURCE" "$HEADER"
  {
    echo
    echo "#define RB_VERSION \"$VERSION\""
    echo "#define RB_IMAGE_NAME \"$IMAGE_NAME\""
    if [ -n "$PIXEL_CLOCK" ]; then
      echo "#define EXAMPLE_LCD_PIXEL_CLOCK_MHZ $PIXEL_CLOCK"
    fi
  } >> "$HEADER"

  if [ -n "$PIXEL_CLOCK" ]; then
    echo "[INFO] Running idf.py $IDF_MODE for $TEMPLATE (PIXEL_CLOCK=$PIXEL_CLOCK)"
  else
    echo "[INFO] Running idf.py $IDF_MODE for $TEMPLATE"
  fi
  # idf.py app only rebuilds the application; the merge also needs the other two
  if ! (
    # An IDF_TARGET of the caller's shell would contradict -DIDF_TARGET
    [ "$CHIP" = esp32s3 ] || export IDF_TARGET="$CHIP"
    if [ "$CHIP" != esp32s3 ] || [ ! -f "$BUILD_DIR/bootloader/bootloader.bin" ] || [ ! -f "$BUILD_DIR/partition_table/partition-table.bin" ]; then
      echo "[INFO] Building bootloader and partition table"
      idf.py "${IDF_ARGS[@]}" bootloader partition-table || exit 1
    fi
    idf.py "${IDF_ARGS[@]}" "$IDF_MODE"
  ); then
    echo "[ERROR] idf.py failed for $TEMPLATE"
    FAILED+=("$OUTFILE")
    return 1
  fi

  mkdir -p "$OUTDIR"
  "$ESPTOOL" --chip "$CHIP" merge_bin -o "$OUTFILE" --flash_mode dio --flash_freq 80m --flash_size "$FLASH_SIZE" \
    "$BOOTLOADER_OFFSET" "$BUILD_DIR/bootloader/bootloader.bin" 0x8000 "$BUILD_DIR/partition_table/partition-table.bin" 0x10000 "$BUILD_DIR/rb_project.bin"
  local MERGE_STATUS=$?
  rm -f "$BUILD_DIR/rb_project.bin"

  # Verify the output file was created and is non-zero; drop partial output
  # so the next run does not skip it
  if [ $MERGE_STATUS -ne 0 ] || [ ! -s "$OUTFILE" ]; then
    echo "[ERROR] Output file not created or empty: \"$OUTFILE\""
    rm -f "$OUTFILE"
    FAILED+=("$OUTFILE")
    return 1
  fi
}

T=main/RB/BuildMachine-Template-
for P in $PIXEL_CLOCKS; do
  echo "[INFO] ===== Building for pixel clock $P ====="
  build DIAG-TOUCH-DEBUG-2.8 "$T" "" app "$P"
  build DIAG-TOUCH-DEBUG-2.1 "$T" "" app "$P"

  build TOUCH-30hz-BT-2.8 "${T}RB-07-" "RB-07-" app "$P"
  build TOUCH-30hz-BT-2.1 "${T}RB-07-" "RB-07-" app "$P"

  build TOUCH-30hz-USB-2.8 "${T}RB-07-" "RB-07-" app "$P"
  build TOUCH-30hz-USB-2.1 "${T}RB-07-" "RB-07-" app "$P"

  build TOUCH-30hz-TRAFFIC-WIRED-USB-2.1 "${T}RB-05-" "RB-05-" app "$P"
  build TOUCH-30hz-TRAFFIC-WIRED-USB-2.8 "${T}RB-05-" "RB-05-" app "$P"

  build TOUCH-30hz-LIGHT-2.1 "${T}RB-02-" "RB-02-" app "$P"
  build TOUCH-30hz-LIGHT-2.8 "${T}RB-02-" "RB-02-" app "$P"

  # Standalone compass: the TRK screen with MAG and GYRO, no GPS
  build NONTOUCH-30hz-MAG-2.8 "${T}RB-02-" "RB-02-" app "$P"
  build TOUCH-30hz-MAG-2.8 "${T}RB-02-" "RB-02-" app "$P"

  build NONTOUCH-30hz-GPS-2.8-AAT "${T}RB-02-" "RB-02-" app "$P"
  build NONTOUCH-30hz-GPS-2.8-ALD "${T}RB-02-" "RB-02-" app "$P"
  build NONTOUCH-30hz-GPS-2.8-GMT "${T}RB-02-" "RB-02-" app "$P"
  build NONTOUCH-30hz-GPS-2.8-MAP "${T}RB-02-" "RB-02-" app "$P"
  build NONTOUCH-30hz-GPS-2.8-SPD "${T}RB-02-" "RB-02-" app "$P"
  build NONTOUCH-30hz-GPS-2.8-TRK "${T}RB-02-" "RB-02-" app "$P"
  build NONTOUCH-30hz-GPS-2.8-TRN "${T}RB-02-" "RB-02-" app "$P"

  build NONTOUCH-30hz-GPSDIAG-2.8 "${T}RB-02-" "RB-02-" app "$P"
  build TOUCH-30hz-GPSDIAG-2.1 "${T}RB-02-" "RB-02-" app "$P"
  build TOUCH-30hz-GPSDIAG-2.8 "${T}RB-02-" "RB-02-" app "$P"

  build NONTOUCH-30hz-TRAFFICDIAG-2.8 "${T}RB-02-" "RB-05-" app "$P"
  build TOUCH-30hz-TRAFFICDIAG-2.1 "${T}RB-02-" "RB-05-" app "$P"
  build TOUCH-30hz-TRAFFICDIAG-2.8 "${T}RB-02-" "RB-05-" app "$P"

  build NONTOUCH-30hz-TRAFFIC-2.8 "${T}RB-02-" "RB-05-" app "$P"
  build TOUCH-30hz-TRAFFIC-2.1 "${T}RB-02-" "RB-05-" app "$P"
  build TOUCH-30hz-TRAFFIC-2.8 "${T}RB-02-" "RB-05-" app "$P"

  build NONTOUCH-30hz-EMS-USB-2.8 "${T}RB-04-" "RB-04-" app "$P"
  build TOUCH-30hz-EMS-USB-2.1 "${T}RB-04-" "RB-04-" app "$P"
  build TOUCH-30hz-EMS-USB-2.8 "${T}RB-04-" "RB-04-" app "$P"

  build NONTOUCH-30hz-GPS-2.8 "${T}RB-02-" "RB-02-" app "$P"
  build NONTOUCH-30hz-GPS-2.8-USBHOST "${T}RB-02-" "RB-02-" app "$P"
  build TOUCH-30hz-GPS-2.1 "${T}RB-02-" "RB-02-" app "$P"
  build TOUCH-30hz-GPS-2.8 "${T}RB-02-" "RB-02-" app "$P"

  build TOUCH-30hz-USB-2.1 "${T}RB-02-" "RB-02-" app "$P"
  build TOUCH-30hz-USB-2.8 "${T}RB-02-" "RB-02-" app "$P"

  build TOUCH-30hz-USB-2.1 "${T}RB-09-" "RB-09-" app "$P"
  build TOUCH-30hz-USB-2.8 "${T}RB-09-" "RB-09-" app "$P"

  # 4" ESP32-S3-Touch-LCD-4 (RB_02_DISPLAY_40): RGB panel, so it follows the pixel clock.
  # Touch only, and no UART templates: GPIO43/44 go to the RS485 transceiver on this board.
  build DIAG-TOUCH-DEBUG-4.0 "${T}" "" app "$P"
  build TOUCH-30hz-USB-4.0 "${T}RB-07-" "RB-07-" app "$P"
  build TOUCH-30hz-TRAFFIC-WIRED-USB-4.0 "${T}RB-05-" "RB-05-" app "$P"
  build TOUCH-30hz-TRAFFICDIAG-4.0 "${T}RB-02-" "RB-05-" app "$P"
  build TOUCH-30hz-TRAFFIC-4.0 "${T}RB-02-" "RB-05-" app "$P"
  build TOUCH-30hz-EMS-USB-4.0 "${T}RB-04-" "RB-04-" app "$P"
  build TOUCH-30hz-USB-4.0 "${T}RB-02-" "RB-02-" app "$P"
  build TOUCH-30hz-USB-4.0 "${T}RB-09-" "RB-09-" app "$P"
done

# 1.75" AMOLED (RB_02_DISPLAY_17, Waveshare ESP32-S3-Touch-AMOLED-1.75): a
# QSPI panel with its own clock, so EXAMPLE_LCD_PIXEL_CLOCK_MHZ does not apply.
# Built once, outside the pixel clock folders: build/RB-<version>/*-1.7.bin.
# Touch only; one per touch variant above.
echo "[INFO] ===== Building for 1.75\" AMOLED (no pixel clock) ====="
build DIAG-TOUCH-DEBUG-1.7 "$T" "" app
build TOUCH-30hz-BT-1.7 "${T}RB-07-" "RB-07-" app
build TOUCH-30hz-USB-1.7 "${T}RB-07-" "RB-07-" app
build TOUCH-30hz-TRAFFIC-WIRED-USB-1.7 "${T}RB-05-" "RB-05-" app
build TOUCH-30hz-LIGHT-1.7 "${T}RB-02-" "RB-02-" app
build TOUCH-30hz-GPSDIAG-1.7 "${T}RB-02-" "RB-02-" app
build TOUCH-30hz-TRAFFICDIAG-1.7 "${T}RB-02-" "RB-05-" app
build TOUCH-30hz-TRAFFIC-1.7 "${T}RB-02-" "RB-05-" app
build TOUCH-30hz-EMS-USB-1.7 "${T}RB-04-" "RB-04-" app
build TOUCH-30hz-GPS-1.7 "${T}RB-02-" "RB-02-" app
build TOUCH-30hz-USB-1.7 "${T}RB-02-" "RB-02-" app
build TOUCH-30hz-USB-1.7 "${T}RB-09-" "RB-09-" app

# 1.46" ESP32-S3-Touch-LCD-1.46 (RB_02_DISPLAY_146): a QSPI panel with its own clock, so built once as the 1.75".
echo "[INFO] ===== Building for 1.46\" LCD (no pixel clock) ====="
build DIAG-TOUCH-DEBUG-1.46 "$T" "" app
build TOUCH-30hz-USB-1.46 "${T}RB-02-" "RB-02-" app

# 3.5" ESP32-S3-Touch-LCD-3.5 (RB_02_DISPLAY_35): an SPI panel with its own
# clock, so built once as the 1.75". Touch only; the same variants.
echo "[INFO] ===== Building for 3.5\" LCD (no pixel clock) ====="
build DIAG-TOUCH-DEBUG-3.5 "$T" "" app
build TOUCH-30hz-BT-3.5 "${T}RB-07-" "RB-07-" app
build TOUCH-30hz-USB-3.5 "${T}RB-07-" "RB-07-" app
build TOUCH-30hz-TRAFFIC-WIRED-USB-3.5 "${T}RB-05-" "RB-05-" app
build TOUCH-30hz-LIGHT-3.5 "${T}RB-02-" "RB-02-" app
build TOUCH-30hz-GPSDIAG-3.5 "${T}RB-02-" "RB-02-" app
build TOUCH-30hz-TRAFFICDIAG-3.5 "${T}RB-02-" "RB-05-" app
build TOUCH-30hz-TRAFFIC-3.5 "${T}RB-02-" "RB-05-" app
build TOUCH-30hz-EMS-USB-3.5 "${T}RB-04-" "RB-04-" app
build TOUCH-30hz-GPS-3.5 "${T}RB-02-" "RB-02-" app
build TOUCH-30hz-USB-3.5 "${T}RB-02-" "RB-02-" app
build TOUCH-30hz-USB-3.5 "${T}RB-09-" "RB-09-" app

# 4" 720x720 MIPI-DSI on an ESP32-P4 (RB_02_DISPLAY_40P4): ESP32-P4-WIFI6-Touch-LCD-4B and
# ESP32-P4-86-Panel-ETH-2RO. No pixel clock. These images are for chip revisions 1.x only
# (sdkconfig.defaults.esp32p4). Flash the merged image at 0x0, as the others.
echo "[INFO] ===== Building for 4\" ESP32-P4 (no pixel clock) ====="
# Only the variants fed over USB: the ESP32-P4 has no Bluetooth of its own (BT, TRAFFIC and
# TRAFFICDIAG), and the UART pins are the SD card here (GPS, GPSDIAG and LIGHT).
build DIAG-TOUCH-DEBUG-4.0P4 "$T" "" app
build TOUCH-30hz-USB-4.0P4 "${T}RB-07-" "RB-07-" app
build TOUCH-30hz-TRAFFIC-WIRED-USB-4.0P4 "${T}RB-05-" "RB-05-" app
build TOUCH-30hz-EMS-USB-4.0P4 "${T}RB-04-" "RB-04-" app
build TOUCH-30hz-USB-4.0P4 "${T}RB-02-" "RB-02-" app
build TOUCH-30hz-USB-4.0P4 "${T}RB-09-" "RB-09-" app

if [ ${#FAILED[@]} -gt 0 ]; then
  echo "[ERROR] ${#FAILED[@]} build(s) failed:"
  printf '  %s\n' "${FAILED[@]}"
  exit 1
fi
echo "All builds completed."
exit 0
