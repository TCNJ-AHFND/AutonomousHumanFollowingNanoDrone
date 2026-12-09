#!/usr/bin/env bash
# Builds and flashes NanoCockpit GAP8 apps onto the AI-deck with an Olimex ARM-USB-TINY-H, using
# Bitcraze's commands and Docker image. Run in Linux or WSL Ubuntu, with the programmer attached
# (on Windows: tools/attach_jtag.ps1 first).
#
# Camera streamer (the laptop does all the work):
#   bash tools/flash_nanocockpit.sh                        # Bitcraze's released image: 160x160 at 60 fps
#   bash tools/flash_nanocockpit.sh --full                 # build from source: 320x320 at 30 fps (2x range)
#
# PULP-Frontnet (person pose network on the GAP8; streams images too) - docs/gap8_transition.md:
#   bash tools/flash_nanocockpit.sh --frontnet             # onboard inference (phases 3-4)
#   bash tools/flash_nanocockpit.sh --frontnet --offboard  # GAP8 forwards the LAPTOP's estimate
#                                                          # to the Crazyflie instead (phase 2)
#
# Add --build-only to any of these to only compile (a test build; no programmer needed).
# Flashing overwrites the GAP8 bootloader (see README > Switching back).
set -euo pipefail

IMAGE=bitcraze/aideck:3.8.1
TAG=2026.10.2                 # aideck-gap8-examples release this was verified with
WORK="${HOME}/aideck"
BIN=aideck_gap8_nanocockpit_streamer.bin
FULL=false
BUILD_ONLY=false
FRONTNET=false
OFFBOARD=false
for arg in "$@"; do
    case "$arg" in
        --full) FULL=true ;;
        --build-only) BUILD_ONLY=true ;;
        --frontnet) FRONTNET=true ;;
        --offboard) OFFBOARD=true ;;
        *) echo "Usage: bash tools/flash_nanocockpit.sh [--full | --frontnet [--offboard]] [--build-only]" >&2
           exit 2 ;;
    esac
done
if $OFFBOARD && ! $FRONTNET; then
    echo "--offboard goes with --frontnet" >&2; exit 2
fi
if $FULL && $FRONTNET; then
    echo "PULP-Frontnet needs the 160x160 HALF format (its input is 160x96); drop --full" >&2; exit 2
fi
EXAMPLE=streamer
$FRONTNET && EXAMPLE=pulp-frontnet

if ! command -v docker >/dev/null; then
    echo "Docker is not installed. Install it with:  curl -fsSL https://get.docker.com | sudo sh" >&2
    exit 1
fi
DOCKER=docker
docker info >/dev/null 2>&1 || DOCKER="sudo docker"

if ! $BUILD_ONLY; then
    olimex_found=false
    for d in /sys/bus/usb/devices/*; do
        if [[ -f "$d/idVendor" && "$(cat "$d/idVendor")" == 15ba && "$(cat "$d/idProduct")" == 002a ]]; then
            olimex_found=true
        fi
    done
    if ! $olimex_found; then
        echo "The Olimex ARM-USB-TINY-H is not visible here." >&2
        echo "On Windows, run tools\\attach_jtag.ps1 in an administrator PowerShell first." >&2
        exit 1
    fi
fi

USB_ARGS=(--device-cgroup-rule="c 189:* rmw" -v /dev/bus:/dev/bus:ro)
[[ -e /dev/serial ]] && USB_ARGS+=(-v /dev/serial:/dev/serial:ro)

mkdir -p "$WORK"
cd "$WORK"
echo "Pulling $IMAGE (about 2 GB the first time)..."
$DOCKER pull "$IMAGE"

if [[ "$EXAMPLE" == streamer ]] && ! $FULL && ! $BUILD_ONLY; then
    echo "Downloading $BIN from Bitcraze's release $TAG..."
    curl -fL -o "$BIN" "https://github.com/bitcraze/aideck-gap8-examples/releases/download/$TAG/$BIN"
    # Bitcraze's "flashing a ready-made image" command.
    $DOCKER run --rm -it -v "${PWD}:/module" -w /module "${USB_ARGS[@]}" "$IMAGE" \
        bash -c 'source /gap_sdk/configs/ai_deck.sh; f='"$BIN"'; gap8-openocd -c "gdb_port disabled; telnet_port disabled; tcl_port disabled" -c "script interface/ftdi/olimex-arm-usb-tiny-h.cfg; script target/gap8revb.tcl; script tcl/flash_image.tcl; script tcl/jtag_boot.tcl; gap_flash_raw_hyper $f $(stat -c %s $f) /gap_sdk/tools/gap8-openocd-tools; exit;"'
    echo
    echo "Done. Unplug the programmer, then power-cycle the Crazyflie."
    exit 0
fi

# Build from source.
[[ -d aideck-gap8-examples ]] || git clone --depth 1 --branch "$TAG" https://github.com/bitcraze/aideck-gap8-examples.git
cd aideck-gap8-examples
CFG=nanocockpit/examples/$EXAMPLE/config.h
git checkout -- "$CFG"       # start from Bitcraze's settings every time
if $FULL; then
    # HIMAX_FORMAT 0 = FULL (324x324, sent as 320x320). FULL tops out around 46 fps, so ask for 30.
    sed -i -E 's/^#define HIMAX_FORMAT( +)\([0-9]+\)/#define HIMAX_FORMAT\1(0)/; s/^#define HIMAX_FRAME_RATE( +)\([0-9.]+f\)/#define HIMAX_FRAME_RATE\1(30.0f)/' "$CFG"
fi
if $OFFBOARD; then
    # The GAP8 receives the estimate from the laptop (needs two-way SPI) instead of computing it.
    sed -i -E 's|^#define NETWORK_ONBOARD_INFERENCE|// #define NETWORK_ONBOARD_INFERENCE|; s|^// #define CPX_SPI_BIDIRECTIONAL|#define CPX_SPI_BIDIRECTIONAL|' "$CFG"
fi
echo "Settings for $EXAMPLE:"
grep -E '^(// )?#define (HIMAX_FORMAT|HIMAX_FRAME_RATE|NETWORK_ONBOARD_INFERENCE|CPX_SPI_BIDIRECTIONAL)\b' "$CFG"

if $BUILD_ONLY; then
    $DOCKER run --rm -v "${PWD}:/module/data/" "$IMAGE" \
        /bin/bash -c "source /gap_sdk/configs/ai_deck.sh; cd /module/data/nanocockpit/examples/$EXAMPLE && make clean build image"
    echo "Build OK - test firmware ($EXAMPLE) compiled, not flashed."
    exit 0
fi

# Bitcraze's "building and flashing an example" commands.
$DOCKER run --rm -it -v "${PWD}:/module/data/" -P \
    -e "GAPY_OPENOCD_CABLE=interface/ftdi/olimex-arm-usb-tiny-h.cfg" "${USB_ARGS[@]}" "$IMAGE" \
    /bin/bash -c "source /gap_sdk/configs/ai_deck.sh; cd /module/data/nanocockpit/examples/$EXAMPLE && make clean build image flash"
echo
echo "Done ($EXAMPLE). Unplug the programmer, then power-cycle the Crazyflie."
