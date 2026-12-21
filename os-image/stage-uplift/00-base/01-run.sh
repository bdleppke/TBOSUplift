#!/bin/bash -e
# Trim what pi-gen stage0/1 installed that a CM4 controller does not need,
# lock root, and give the service user sudo.

on_chroot << EOF
set -e
# CM4 boots kernel8.img (linux-image-rpi-v8). The Pi 5 kernel and the headers
# are only needed for Pi 5 or out-of-tree modules.
apt-get purge -y linux-image-rpi-2712 linux-headers-rpi-2712 linux-headers-rpi-v8 || true
apt-get autoremove --purge -y
apt-get clean

# stage1 sets root:root; stage2 (not used here) normally locks it.
usermod --pass='*' root
adduser ${FIRST_USER_NAME} sudo
EOF
