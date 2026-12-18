#!/bin/bash
# Build the TBOS UPLIFT CM4 image with pi-gen (Raspberry Pi's own image
# builder): pi-gen stage0 + stage1 (minimal bootable Raspberry Pi OS Trixie,
# 64-bit) + stage-uplift (this folder). See README.md.
#
#   cp config.example config      # then set UPLIFT_SRC or UPLIFT_BIN
#   FIRST_USER_PASS='...' ./build.sh
#
# Runs on Linux: best on a Raspberry Pi 4/5 with 64-bit Raspberry Pi OS
# Trixie (native, no emulation); or any Linux PC with Docker (USE_DOCKER=1).
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
[ -f "$HERE/config" ] || { echo "No config: cp config.example config, then edit it"; exit 1; }
# shellcheck source=config.example
source "$HERE/config"

PI_GEN_REF="${PI_GEN_REF:-2026-12-15-raspios-trixie-arm64}"
PIGEN_DIR="${PIGEN_DIR:-$HOME/tbos-pi-gen}"   # pi-gen refuses paths with spaces

if [ -z "${FIRST_USER_PASS:-}" ]; then
	echo "Set the login password: FIRST_USER_PASS='...' ./build.sh"
	exit 1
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
	git -C "$PIGEN_DIR" checkout -q "$PI_GEN_REF"
fi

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
	tar -C "$UPLIFT_SRC" --exclude=.git --exclude=build --exclude=.vscode -cf - . | tar -C "$APP/src" -xf -
elif [ -n "${UPLIFT_BIN:-}" ]; then
	mkdir -p "$APP/bin"
	install -m 755 "$UPLIFT_BIN" "$APP/bin/${UPLIFT_BIN_NAME:-uplift}"
fi

# 4. pi-gen config (holds the password: private, removed after the build)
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
		CTR_LIBS_YEAR PHOENIX6_VERSION CAN_BITRATE DATA_PART_MIB READONLY_ROOT; do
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
