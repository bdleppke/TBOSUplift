#!/bin/bash
# Build the TBOS UPLIFT CM4 image with pi-gen (Raspberry Pi's own image
# builder): pi-gen stage0 + stage1 (minimal bootable Raspberry Pi OS Trixie,
# 64-bit) + stage-uplift (this folder). See README.md.
#
#   cp config.example config      # then set UPLIFT_SRC or UPLIFT_BIN
#   FIRST_USER_PASS='...' WIFI_PASS='...' ./build.sh
#
# Runs on Linux: best on a Raspberry Pi 4/5 with 64-bit Raspberry Pi OS
# Trixie (native, no emulation); or any Linux PC with Docker (USE_DOCKER=1).
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
[ -f "$HERE/config" ] || { echo "No config: cp config.example config, then edit it"; exit 1; }
# shellcheck source=config.example
source "$HERE/config"

PI_GEN_REF="${PI_GEN_REF:-2026-12-15-raspios-trixie-arm64}"

# Relative UPLIFT_SRC / UPLIFT_BIN are relative to this folder (os-image), so
# ".." is the TBOSUplift checkout this folder is in, wherever it is run from.
abs_path() { # path -> absolute path, or empty if it doesn't exist
	case "$1" in
	/*) [ -e "$1" ] && printf '%s' "$1" ;;
	*) [ -e "$HERE/$1" ] && printf '%s' "$(cd "$(dirname "$HERE/$1")" && pwd)/$(basename "$1")" ;;
	esac
}
for v in UPLIFT_SRC UPLIFT_BIN; do
	if [ -n "${!v:-}" ]; then
		p="$(abs_path "${!v}")" || true
		[ -n "$p" ] || { echo "$v=${!v} not found (relative paths start from $HERE)"; exit 1; }
		[ -d "$p" ] && p="$(cd "$p" && pwd)" # tidy "a/.." for the log
		printf -v "$v" '%s' "$p"
	fi
done
PIGEN_DIR="${PIGEN_DIR:-$HOME/tbos-pi-gen}"   # pi-gen refuses paths with spaces

if [ -z "${FIRST_USER_PASS:-}" ]; then
	echo "Set the login password: FIRST_USER_PASS='...' ./build.sh"
	exit 1
fi
WIFI_AP="${WIFI_AP:-1}"
WIFI_SSID="${WIFI_SSID:-TBOSWIFI}"
WIFI_COUNTRY="${WIFI_COUNTRY:-US}"
WIFI_CHANNEL="${WIFI_CHANNEL:-6}"
WIFI_SSH="${WIFI_SSH:-0}"
WIFI_OPEN_PORTS="${WIFI_OPEN_PORTS:-}"
LEGACY_LIBS="${LEGACY_LIBS:-1}"
if [ "$WIFI_AP" = 1 ]; then
	WIFI_PASS="${WIFI_PASS:-}"
	if [ "${#WIFI_PASS}" -lt 8 ] || [ "${#WIFI_PASS}" -gt 63 ] || LC_ALL=C grep -q '[^ -~]' <<< "$WIFI_PASS"; then
		echo "Set the $WIFI_SSID Wi-Fi password, 8-63 plain characters:"
		echo "  FIRST_USER_PASS='...' WIFI_PASS='...' ./build.sh     (or WIFI_AP=\"0\" in config for no Wi-Fi)"
		exit 1
	fi
	if [ "${#WIFI_SSID}" -lt 1 ] || [ "${#WIFI_SSID}" -gt 32 ]; then
		echo "WIFI_SSID must be 1-32 characters"
		exit 1
	fi
fi
if [ -n "${UPLIFT_SRC:-}" ] && [ -n "${UPLIFT_BIN:-}" ]; then
	echo "Set UPLIFT_SRC or UPLIFT_BIN, not both"
	exit 1
fi
if [ -z "${UPLIFT_SRC:-}" ] && [ -z "${UPLIFT_BIN:-}" ] && [ "${ALLOW_NO_APP:-0}" != 1 ]; then
	echo "Set UPLIFT_SRC (TBOSUplift checkout) or UPLIFT_BIN (prebuilt executable) in config"
	exit 1
fi
if [ -n "${UPLIFT_SRC:-}" ] && [ ! -f "$UPLIFT_SRC/CMakeLists.txt" ]; then
	echo "UPLIFT_SRC=$UPLIFT_SRC has no CMakeLists.txt"
	exit 1
fi
if [ -n "${UPLIFT_BIN:-}" ] && [ ! -f "$UPLIFT_BIN" ]; then
	echo "UPLIFT_BIN=$UPLIFT_BIN not found"
	exit 1
fi
case "$PIGEN_DIR" in *" "*) echo "PIGEN_DIR must not contain spaces"; exit 1 ;; esac

# 1. pi-gen at a fixed release
if [ ! -d "$PIGEN_DIR/.git" ]; then
	git clone --depth 1 --branch "$PI_GEN_REF" https://github.com/RPi-Distro/pi-gen "$PIGEN_DIR"
else
	git -C "$PIGEN_DIR" fetch --depth 1 origin tag "$PI_GEN_REF"
	git -C "$PIGEN_DIR" checkout -q -f "$PI_GEN_REF"
fi
# pi-gen sizes the image as our files + 20% + 200 MiB, then downloads fresh
# package lists into it. That overflows a system this small ("No space left on
# device" inside the image, however empty this machine's disk is), so add 1 GiB.
# It stays empty: it compresses to almost nothing.
PRERUN="$PIGEN_DIR/export-image/prerun.sh"
sed -i 's/0\.2 + 200 \* 1024 \* 1024/0.2 + 1224 * 1024 * 1024/' "$PRERUN"
grep -q '0\.2 + 1224 \* 1024 \* 1024' "$PRERUN" || { echo "Could not set the image size margin in $PRERUN"; exit 1; }

# 2. Our stage, with Unix line endings and the run scripts executable
STAGE="$PIGEN_DIR/stage-uplift"
rm -rf "$STAGE"
cp -r "$HERE/stage-uplift" "$STAGE"
find "$STAGE" -type f ! -name '*.gpg' -exec sed -i 's/\r$//' {} +
find "$STAGE" -name '*.sh' -exec chmod +x {} +

# 3. The uplift service (source or binary)
APP="$STAGE/04-app/files"
rm -rf "$APP"
mkdir -p "$APP"
if [ -n "${UPLIFT_SRC:-}" ]; then
	mkdir -p "$APP/src"
	tar -C "$UPLIFT_SRC" --exclude=.git --exclude=build --exclude=.vscode --exclude=./os-image -cf - . | tar -C "$APP/src" -xf -
	# Libraries the code needs that Trixie does not package (pigpio) or only has
	# in an incompatible version (sdbus-c++ 2.x). 04-app builds them in the image.
	fetch_dep() { # name url tag commit
		git clone -q --depth 1 --branch "$3" "$2" "$APP/deps/$1"
		[ "$(git -C "$APP/deps/$1" rev-parse HEAD)" = "$4" ] || { echo "$1 $3 is not the expected commit"; exit 1; }
		rm -rf "$APP/deps/$1/.git"
	}
	if [ "$LEGACY_LIBS" = 1 ]; then
		mkdir -p "$APP/deps"
		if grep -qE '^[^#]*pigpio' "$UPLIFT_SRC/CMakeLists.txt"; then
			fetch_dep pigpio https://github.com/joan2937/pigpio v79 c33738a320a3e28824af7807edafda440952c05d
		fi
		if grep -qE '^[^#]*sdbus-c\+\+' "$UPLIFT_SRC/CMakeLists.txt"; then
			fetch_dep sdbus-cpp https://github.com/Kistler-Group/sdbus-cpp v1.6.0 7450515d0bc632b871d0d3f549ddb24783dd008f
		fi
	fi
elif [ -n "${UPLIFT_BIN:-}" ]; then
	mkdir -p "$APP/bin"
	install -m 755 "$UPLIFT_BIN" "$APP/bin/${UPLIFT_BIN_NAME:-uplift}"
fi

# 4. pi-gen config (holds the passwords: private, removed after the build)
CFG="$PIGEN_DIR/config"
trap 'rm -f "$CFG"' EXIT
umask 077
{
	echo "IMG_NAME=$(printf %q "${IMG_NAME:-tbos-uplift}")"
	echo "PI_GEN_RELEASE='TBOS UPLIFT'"
	echo "RELEASE=trixie"
	echo "TARGET_HOSTNAME=$(printf %q "${TARGET_HOSTNAME:-tbos-uplift}")"
	echo "FIRST_USER_NAME=$(printf %q "${FIRST_USER_NAME:-tbos}")"
	echo "FIRST_USER_PASS=$(printf %q "$FIRST_USER_PASS")"
	echo "DISABLE_FIRST_BOOT_USER_RENAME=1"
	echo "ENABLE_SSH=0"
	echo "LOCALE_DEFAULT=en_US.UTF-8"
	echo "KEYBOARD_KEYMAP=us"
	echo "KEYBOARD_LAYOUT='English (US)'"
	echo "TIMEZONE_DEFAULT=Etc/UTC"
	echo "DEPLOY_COMPRESSION=$(printf %q "${DEPLOY_COMPRESSION:-xz}")"
	# BASE_DIR is pi-gen's own folder (also inside Docker)
	echo 'STAGE_LIST="${BASE_DIR}/stage0 ${BASE_DIR}/stage1 ${BASE_DIR}/stage-uplift"'
	for v in UPLIFT_BIN_NAME UPLIFT_EXTRA_BUILD_DEPS UPLIFT_EXTRA_RUNTIME_DEPS ALLOW_NO_APP \
		CTR_LIBS_YEAR PHOENIX6_VERSION CAN_BITRATE DATA_PART_MIB READONLY_ROOT \
		WIFI_AP WIFI_SSID WIFI_PASS WIFI_COUNTRY WIFI_CHANNEL WIFI_SSH WIFI_OPEN_PORTS; do
		echo "export $v=$(printf %q "${!v:-}")"
	done
} > "$CFG"
umask 022

# 5. Build
cd "$PIGEN_DIR"
if [ "${USE_DOCKER:-0}" = 1 ]; then
	./build-docker.sh
else
	sudo ./build.sh
fi

echo
echo "Image:"
ls -l "$PIGEN_DIR/deploy/" | grep -E "${IMG_NAME:-tbos-uplift}" || ls -l "$PIGEN_DIR/deploy/"
