#!/bin/bash -e
# Boot partition: CM4-only config.txt, serial-console cmdline (no resize,
# no HDMI console), and an fstab with /boot/firmware read-only.
# export-image replaces ROOTDEV/BOOTDEV with PARTUUIDs.

install -m 644 files/config.txt "${ROOTFS_DIR}/boot/firmware/config.txt"
install -m 644 files/cmdline.txt "${ROOTFS_DIR}/boot/firmware/cmdline.txt"
install -m 644 files/fstab "${ROOTFS_DIR}/etc/fstab"
