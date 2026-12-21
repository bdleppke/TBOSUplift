#!/bin/bash -e
# can0 via systemd-networkd, logs in RAM, SoC watchdog, i2c-dev, Bluetooth
# unblocked, and nothing at boot that a controller with no network needs.

BITRATE="${CAN_BITRATE:-1M}"

install -d "${ROOTFS_DIR}/etc/systemd/network"
sed "s/@CAN_BITRATE@/${BITRATE}/" files/80-can0.network \
	> "${ROOTFS_DIR}/etc/systemd/network/80-can0.network"
install -m 644 files/80-can.link "${ROOTFS_DIR}/etc/systemd/network/80-can.link"

install -d "${ROOTFS_DIR}/etc/systemd/journald.conf.d" "${ROOTFS_DIR}/etc/systemd/system.conf.d"
install -m 644 files/journald-volatile.conf "${ROOTFS_DIR}/etc/systemd/journald.conf.d/tbos.conf"
install -m 644 files/watchdog.conf "${ROOTFS_DIR}/etc/systemd/system.conf.d/tbos-watchdog.conf"

install -d "${ROOTFS_DIR}/etc/modules-load.d"
echo i2c-dev > "${ROOTFS_DIR}/etc/modules-load.d/i2c-dev.conf"

# Same as pi-gen stage2: keep the on-board Bluetooth unblocked
install -d "${ROOTFS_DIR}/var/lib/systemd/rfkill"
for addr in 107d50c000.serial 3f215040.serial 20215040.serial fe215040.serial soc; do
	echo 0 > "${ROOTFS_DIR}/var/lib/systemd/rfkill/platform-${addr}:bluetooth"
done

on_chroot << EOF
set -e
systemctl enable systemd-networkd.service
# No network, no RTC, no package updates in the field. Masked so the
# first-boot preset pass cannot turn them back on.
for u in systemd-networkd-wait-online.service systemd-timesyncd.service \
	systemd-firstboot.service apt-daily.timer apt-daily-upgrade.timer \
	dpkg-db-backup.timer fstrim.timer e2scrub_all.timer e2scrub_reap.service \
	man-db.timer getty@tty1.service; do
	systemctl mask "\$u"
done
EOF
