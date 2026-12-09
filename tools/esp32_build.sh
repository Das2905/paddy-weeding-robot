#!/bin/bash
# Compile check of the ESP32 firmware with arduino-cli (core esp32:esp32 3.x + libraries). Nothing is flashed.
#   tools/esp32_build.sh              (first run downloads the ESP32 core and toolchain, ~1-2 GB, into ./build/arduino)
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
AD="$HERE/build/arduino"
CLI="$AD/bin/arduino-cli"
mkdir -p "$AD/bin"
VER=1.6.0                                    # official release archive, checked against the published SHA-256
if [ ! -x "$CLI" ]; then
  case "$(uname -s)_$(uname -m)" in
    Darwin_arm64) PKG=macOS_ARM64 ;; Darwin_x86_64) PKG=macOS_64bit ;; Linux_x86_64) PKG=Linux_64bit ;; Linux_aarch64) PKG=Linux_ARM64 ;;
    *) echo "unsupported platform"; exit 1 ;;
  esac
  F="arduino-cli_${VER}_${PKG}.tar.gz"; URL="https://github.com/arduino/arduino-cli/releases/download/v$VER"
  curl -fsSL -o "$AD/$F" "$URL/$F"; curl -fsSL -o "$AD/checksums.txt" "$URL/$VER-checksums.txt"
  (cd "$AD" && grep " $F\$" checksums.txt | shasum -a 256 -c -)
  tar xzf "$AD/$F" -C "$AD/bin" arduino-cli
fi
export ARDUINO_DIRECTORIES_DATA="$AD/data" ARDUINO_DIRECTORIES_DOWNLOADS="$AD/downloads" ARDUINO_DIRECTORIES_USER="$AD/user"
cli() { "$CLI" --config-file "$AD/arduino-cli.yaml" "$@"; }   # everything stays inside build/arduino
[ -f "$AD/arduino-cli.yaml" ] || cli config init --dest-file "$AD/arduino-cli.yaml" > /dev/null
cli config set board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
cli core update-index > /dev/null
cli core list | grep -q "^esp32:esp32" || cli core install esp32:esp32
for lib in "ESP32Encoder" "Adafruit PWM Servo Driver Library" "Async TCP" "ESP Async WebServer"; do
  cli lib install "$lib" > /dev/null 2>&1 || cli lib install "$lib"
done
# sketch = platform files + the portable core
SK="$HERE/build/esp32_sketch/weeder_esp32"
rm -rf "$SK"; mkdir -p "$SK"
cp "$HERE"/firmware/esp32/weeder_esp32/* "$SK/"
cp "$HERE"/firmware/core/*.h "$HERE"/firmware/core/*.cpp "$SK/"
cli compile --fqbn esp32:esp32:esp32 --warnings default --build-path "$HERE/build/esp32_out" "$SK" 2>&1 | tail -25
