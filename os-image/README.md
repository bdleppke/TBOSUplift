# TBOS UPLIFT CM4 image

This builds an eMMC image for the CM4 that holds only what the `uplift` service needs. It's built with
[pi-gen](https://github.com/RPi-Distro/pi-gen), Raspberry Pi's own image builder, pinned to release
`2026-12-15-raspios-trixie-arm64`. The image uses pi-gen's two minimal stages (bootable Raspberry Pi OS
Trixie, 64-bit) plus `stage-uplift/`. It skips stage2 ("Lite"), so it has no NetworkManager,
avahi, compilers or Python.

## Status

The image has not been booted on a board yet. `master` (checked at `9c902a9`) is still written for the
prototype Pi, so the recipe helps it along:

* **pigpio and sdbus-c++ 1.x:** Trixie has no pigpio library and only sdbus-c++ 2.x. With `LEGACY_LIBS="1"`
  (the default) the image builds pigpio v79 and sdbus-c++ 1.6.0 from source, and supplies the
  `Findpigpio.cmake` that CMake asks for. Set it to 0 once the code uses libgpiod and sdbus-c++ 2.x.
* **Phoenix 6:** the code needs the 2025 season (`CTR_LIBS_YEAR="2025"`, the default). It does not compile with
  2024. The motor firmware must be from the same season.
* **Saved positions:** the app saves the platform position in `towerPositions.txt`. If that file is missing it
  takes the current position as 0, even with the platform raised. So `uplift` runs in `/var/lib/uplift`, on the
  partition that survives reboots, and does not start if that partition is missing. A sudden power cut can
  still lose the last 5-10 s of movement, so check the position after one.

Still to change in the app for the new controller board:

* **Motors:** nothing drives MOTOR_EN (GPIO12) or the watchdog input (GPIO18), so the board keeps the motors off.
* **GPIO24** was the shutdown button. It is now the power-fail signal, which also shuts the Pi down.


## What's in it

| Area | Contents |
|---|---|
| Kernel and boot | CM4 kernel only. The Pi 5 kernel and the kernel headers are removed. `config.txt` has the controller board's settings: `mcp251xfd` on SPI0 with INT on GPIO25, I2C1 at 1 MHz, `gpio-poweroff` on GPIO26, `ant2`, `force_eeprom_read=0`, `disable_poe_fan=1`. The serial console is on the debug UART (J10) |
| CAN | `can0` comes up at 1 Mbit/s through systemd-networkd, with a 1024-frame TX queue and bus-off auto-restart. Also included: `can-utils` and `iproute2` |
| Motors | CTRE `phoenix6`, from CTRE's apt repo. The code needs the 2025 season |
| BLE | `bluez` and `bluez-firmware`, using the CM4 radio on the U.FL antenna |
| Wi-Fi | Access point `TBOSWIFI` (WPA2, 2.4 GHz channel 6), made with `hostapd`. The board is `10.42.0.1` and gives out addresses. There is no internet. A firewall blocks everything on Wi-Fi except ping and the ports you open |
| GPIO and FRAM | `libgpiod3` (libgpiod v2, as `BoardIO.h` uses), the `gpiod` tools, `i2c-tools` and `i2c-dev` |
| Service | `/opt/uplift/uplift` runs as `uplift.service`, which restarts it 1 s after any crash. It waits up to 5 s for `can0`. Extra arguments go in `/etc/default/uplift` |
| Storage | Root is read-only (overlayroot) from the 2nd boot on. The BLE bonds and the saved positions live on a 256 MB `tbosdata` partition, made on first boot. Logs are kept in RAM only |
| Safety net | The BCM2711 hardware watchdog (14 s) reboots the board if the kernel or systemd hangs. It is separate from the U12 motor watchdog |
| Login | Debug UART, as user `tbos` with the password you give at build time. SSH over Wi-Fi only if you set `WIFI_SSH="1"`. Root is locked |

## Build

You need a Linux machine. The simplest choice is a **Raspberry Pi 4 or 5** running 64-bit Raspberry Pi
OS Trixie on a spare SD card. It builds natively and can also compile `uplift`. It needs about 20 GB
free and takes about 30–60 min.

An x86 Linux PC also works with Docker, after registering arm64 emulation once:
`docker run --privileged --rm tonistiigi/binfmt --install arm64`. Then set `USE_DOCKER="1"`.

1. Clone this repo on the build machine, then `cd TBOSUplift/os-image`.
2. `cp config.example config`, then edit `config`. Set **one** of these:
   * `UPLIFT_SRC=".."` (the default): the TBOSUplift checkout this `os-image` folder is in, whatever
     branch is checked out. Relative paths start from the `os-image` folder; an absolute path such as
     `/home/tbos/TBOSUplift` works too. The image build compiles it with CMake and then removes the
     compilers.
   * `UPLIFT_BIN=/path/to/uplift`, a prebuilt aarch64 binary. Build it on a Trixie Pi against the same
     `phoenix6` version.

   Also set `CTR_LIBS_YEAR` (or `PHOENIX6_VERSION`) to the Phoenix 6 season the code was written for.
3. Run `FIRST_USER_PASS='choose-one' WIFI_PASS='choose-another' ./build.sh`. `WIFI_PASS` is the TBOSWIFI
   password, 8-63 characters. On a native build it will ask for sudo.
   * Missing host packages: pi-gen names them. Install them with `sudo apt install ...` and run it
     again.
   * The build stops with a clear message if `uplift` needs a library the image doesn't have. Add the
     package to `UPLIFT_EXTRA_RUNTIME_DEPS` and run it again.
4. The output is `~/tbos-pi-gen/deploy/image_<date>-tbos-uplift.img.xz`, plus a `.bmap` file.

## Wi-Fi

Join `TBOSWIFI` with the `WIFI_PASS` you built with. Phones may say "no internet"; that is expected, and they
keep using mobile data. Settings are in `config`:

* `WIFI_SSH="1"` allows `ssh tbos@10.42.0.1`. Use a strong `FIRST_USER_PASS` with it.
* `WIFI_OPEN_PORTS` opens other TCP ports. The default, `"1250"`, is the Phoenix diagnostic server, so
  **Phoenix Tuner X** works over the Wi-Fi: join TBOSWIFI, then in Tuner X set the target to `10.42.0.1`
  (port 1250). The server runs while the `uplift` service runs. Anyone on the Wi-Fi can then change motor
  settings and firmware and run the motors, so keep `WIFI_PASS` secret, or set `WIFI_OPEN_PORTS=""` once
  tuning is done.
* **Never open 8888.** pigpio listens there and lets anyone who reaches it drive the GPIO pins.
* `WIFI_AP="0"` turns Wi-Fi off.

Wi-Fi and Bluetooth share one radio and antenna. Test the phone app's range and its stop-on-disconnect with
Wi-Fi in use.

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
* `uplift` must only write files in its working directory, `/var/lib/uplift`. Files written anywhere else
  only go to RAM and are lost at reboot.
* Move the platform, reboot, and check that `journalctl -u uplift -b` shows the same positions as before.
* Phoenix 6 hoot logging also uses RAM, so turn it off or point it at
  `/run`.
* If the app's BLE needs a BlueZ option, such as `--experimental`, add a drop-in for
  `bluetooth.service`.
* Power-off: `sudo poweroff` should drop GPIO26 high after halt and clear the wake latch. The board
  should then draw less than 0.5 mA.
