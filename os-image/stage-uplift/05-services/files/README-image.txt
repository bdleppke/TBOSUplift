TBOS UPLIFT controller image (Raspberry Pi OS Trixie Lite subset, 64-bit, CM4)

Log in on the debug UART (J10, 115200 8N1) as the user set at build time.

  tbos-maint status           read-only root? bonds partition? service state
  journalctl -u uplift -b     this boot's uplift log (logs are RAM only)
  sudo systemctl restart uplift
  ip -details -statistics link show can0
  candump can0
  gpioinfo; gpioget -c gpiochip0 20  (20 = ESTOP_OK, active = released)
  i2cdetect -y 1                      (FRAM at 0x50)

The root filesystem is read-only (overlayroot): anything you change is lost
at reboot. To update uplift:
  sudo tbos-maint rw && sudo reboot
  copy the new binary to /opt/uplift/
  sudo tbos-maint ro && sudo reboot
Or for a single change: sudo overlayroot-chroot

BLE bonds live on the small 'tbosdata' partition mounted on /var/lib/bluetooth.
