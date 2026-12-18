# TBOS UPLIFT CM4 image

This builds an eMMC image for the CM4 that holds only what the `uplift` service needs. It's built with
[pi-gen](https://github.com/RPi-Distro/pi-gen), Raspberry Pi's own image builder, pinned to release
`2026-12-15-raspios-trixie-arm64`. The image uses pi-gen's two minimal stages (bootable Raspberry Pi OS
Trixie, 64-bit) plus `stage-uplift/`. It skips stage2 ("Lite"), so it has no Wi-Fi, NetworkManager,
SSH, avahi, compilers or Python.

## Status: the current code doesn't build in this image yet

The image has never been built or booted. It targets the new CM4 controller board, and `master` (checked at
`9c902a9`) is still written for the prototype Pi. These need to change in the app first:

* **pigpio:** `main.cpp` and `CMakeLists.txt` need the pigpio C library, which isn't packaged for Trixie.
  Move the GPIO code to libgpiod v2, which the image includes.
* **sdbus-c++:** the BLE code uses the 1.x API and Trixie ships 2.x, so it needs porting. Then set
  `UPLIFT_EXTRA_BUILD_DEPS="libsdbus-c++-dev"` in `config`.
* **Saved positions:** `towerPositions.txt` is written to the working directory. With the read-only root it
  would be lost at every reboot. Store the positions in the board's FRAM instead.
* **Board signals:** the new board needs MOTOR_EN (GPIO12) and the watchdog input (GPIO18) driven before the
  motors can run. GPIO24 was the shutdown button and is now the power-fail signal.
* **Phoenix 6 version:** `config.example` uses the 2024 season, but `vendordeps/Phoenix6.json` says 25.4.0.
  Set `CTR_LIBS_YEAR` to the one the code really builds against.

Until then, `ALLOW_NO_APP="1"` builds the OS without the service, for board bring-up.

## What's in it

| Area | Contents |
|---|---|
| Kernel and boot | CM4 kernel only. The Pi 5 kernel and the kernel headers are removed. `config.txt` has the controller board's settings: `mcp251xfd` on SPI0 with INT on GPIO25, I2C1 at 1 MHz, `gpio-poweroff` on GPIO26, `ant2`, `force_eeprom_read=0`, `disable_poe_fan=1`. Wi-Fi is off, and the serial console is on the debug UART (J10) |
| CAN | `can0` comes up at 1 Mbit/s through systemd-networkd, with a 1024-frame TX queue and bus-off auto-restart. Also included: `can-utils` and `iproute2` |
| Motors | CTRE `phoenix6`, from CTRE's apt repo. The 2024 season matches the prototype Pi |
| BLE | `bluez` and `bluez-firmware`, using the CM4 radio on the U.FL antenna |
| GPIO and FRAM | `libgpiod3` (libgpiod v2, as `BoardIO.h` uses), the `gpiod` tools, `i2c-tools` and `i2c-dev` |
| Service | `/opt/uplift/uplift` runs as `uplift.service`, which restarts it 1 s after any crash. It waits up to 5 s for `can0`. Extra arguments go in `/etc/default/uplift` |
| Storage | Root is read-only (overlayroot) from the 2nd boot on. The BLE bonds live on a 256 MB `tbosdata` partition, made on first boot and mounted `sync` on `/var/lib/bluetooth`. Logs are kept in RAM only |
| Safety net | The BCM2711 hardware watchdog (14 s) reboots the board if the kernel or systemd hangs. It is separate from the U12 motor watchdog |
| Login | Debug UART only, as user `tbos` with the password you give at build time. Root is locked. There is no network and no SSH |

## Build

You need a Linux machine. The simplest choice is a **Raspberry Pi 4 or 5** running 64-bit Raspberry Pi
OS Trixie on a spare SD card. It builds natively and can also compile `uplift`. It needs about 20 GB
free and takes about 30–60 min.

An x86 Linux PC also works with Docker, after registering arm64 emulation once:
`docker run --privileged --rm tonistiigi/binfmt --install arm64`. Then set `USE_DOCKER="1"`.

1. Clone this repo on the build machine, then `cd TBOSUplift/os-image`.
2. `cp config.example config`, then edit `config`. Set **one** of these:
   * `UPLIFT_SRC=/home/you/TBOSUplift`. The image build compiles it with CMake and then removes the
     compilers.
   * `UPLIFT_BIN=/path/to/uplift`, a prebuilt aarch64 binary. Build it on a Trixie Pi against the same
     `phoenix6` version.

   Also set `CTR_LIBS_YEAR` (or `PHOENIX6_VERSION`) to the Phoenix 6 season the code was written for.
3. Run `FIRST_USER_PASS='choose-one' ./build.sh`. On a native build it will ask for sudo.
   * Missing host packages: pi-gen names them. Install them with `sudo apt install ...` and run it
     again.
   * The build stops with a clear message if `uplift` needs a library the image doesn't have. Add the
     package to `UPLIFT_EXTRA_RUNTIME_DEPS` and run it again.
4. The output is `~/tbos-pi-gen/deploy/image_<date>-tbos-uplift.img.xz`, plus a `.bmap` file.

## Flash the CM4 eMMC

1. Fit jumper JP1 (nRPIBOOT). Connect J9 (USB-C) to the PC, and power the board from SW1.
2. Run `rpiboot`. The eMMC then appears as a USB drive.
3. Write the `.img.xz` with Raspberry Pi Imager: choose "Use custom" and **skip** OS customisation.
   You can also use `bmaptool copy`.
4. Remove JP1 and power-cycle the board. On first boot the board does the following:
   1. It creates the `tbosdata` partition.
   2. It switches the root to read-only.
   3. It reboots once by itself.

   After that, boot to `uplift` should take about 10–15 s.

## On the board (debug UART J10, 115200 8N1)

```
tbos-maint status            # read-only root? bond partition mounted? uplift running?
journalctl -u uplift -b      # this boot's log
candump can0                 # Kraken traffic
sudo tbos-maint rw && sudo reboot    # writable root, e.g. to replace /opt/uplift/uplift
sudo tbos-maint ro && sudo reboot    # back to read-only
```

## Check on the first board

These were written from the board's design notes and can't be tested until the board and the code are
together:

* Check `ip -details link show can0` for `mcp251xfd`, `bitrate 1000000` and state ERROR-ACTIVE.
  Phoenix Tuner X should see all 4 Krakens.
* `uplift` must not write files under `/opt/uplift` or `/home` in normal use. They would only go to
  RAM and be lost at reboot. Phoenix 6 hoot logging also uses RAM, so turn it off or point it at
  `/run`.
* If the app's BLE needs a BlueZ option, such as `--experimental`, add a drop-in for
  `bluetooth.service`.
* Power-off: `sudo poweroff` should drop GPIO26 high after halt and clear the wake latch. The board
  should then draw less than 0.5 mA.
