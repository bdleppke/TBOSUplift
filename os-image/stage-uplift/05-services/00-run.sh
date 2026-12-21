#!/bin/bash -e
# Install and enable: uplift.service, the BLE-bond data partition, the
# one-time first-boot step (read-only root), and the tbos-maint helper.

BIN="${UPLIFT_BIN_NAME:-uplift}"
SBIN="${ROOTFS_DIR}/usr/local/sbin"
UNITS="${ROOTFS_DIR}/etc/systemd/system"

install -d "${SBIN}" "${UNITS}"
install -m 755 files/tbos-wait-can "${SBIN}/tbos-wait-can"
install -m 755 files/tbos-maint "${SBIN}/tbos-maint"
sed "s/@DATA_PART_MIB@/${DATA_PART_MIB:-256}/" files/tbos-data > "${SBIN}/tbos-data"
sed "s/@READONLY_ROOT@/${READONLY_ROOT:-1}/" files/tbos-firstboot > "${SBIN}/tbos-firstboot"
chmod 755 "${SBIN}/tbos-data" "${SBIN}/tbos-firstboot"

sed "s/@BIN@/${BIN}/g" files/uplift.service > "${UNITS}/uplift.service"
install -m 644 files/tbos-data.service "${UNITS}/tbos-data.service"
install -m 644 files/tbos-firstboot.service "${UNITS}/tbos-firstboot.service"
chmod 644 "${UNITS}/uplift.service"

# Write changed data to the eMMC within about 5-10 s (default 30-35 s)
install -d "${ROOTFS_DIR}/etc/sysctl.d"
printf 'vm.dirty_expire_centisecs = 500\nvm.dirty_writeback_centisecs = 500\n' \
	> "${ROOTFS_DIR}/etc/sysctl.d/80-tbos-data.conf"

cat > "${ROOTFS_DIR}/etc/default/uplift" << 'EOF'
# Extra command-line arguments for /opt/uplift (read by uplift.service)
UPLIFT_ARGS=""
EOF

install -m 644 files/README-image.txt "${ROOTFS_DIR}/opt/uplift/README-image.txt"

on_chroot << EOF
set -e
systemctl enable tbos-data.service tbos-firstboot.service uplift.service bluetooth.service
EOF
