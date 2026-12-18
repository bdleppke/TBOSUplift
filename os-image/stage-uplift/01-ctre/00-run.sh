#!/bin/bash -e
# CTRE Phoenix 6 from CTRE's apt repo. CTR_LIBS_YEAR picks the library season:
# the uplift code needs 2025 or newer (motor config with units).

YEAR="${CTR_LIBS_YEAR:-2025}"

install -d "${ROOTFS_DIR}/usr/share/keyrings"
curl -fsSL https://deb.ctr-electronics.com/ctr-pubkey.gpg \
	-o "${ROOTFS_DIR}/usr/share/keyrings/ctr-pubkey.gpg"

cat > "${ROOTFS_DIR}/etc/apt/sources.list.d/ctr${YEAR}.list" << EOF
# CTRE Phoenix 6 libraries (season ${YEAR})
deb [signed-by=/usr/share/keyrings/ctr-pubkey.gpg] https://deb.ctr-electronics.com/libs/${YEAR} stable main
EOF

PKG=phoenix6
if [ -n "${PHOENIX6_VERSION}" ]; then
	PKG="phoenix6=${PHOENIX6_VERSION}"
fi

on_chroot << EOF
set -e
apt-get update
apt-get install -y --no-install-recommends ${PKG}
apt-get clean
EOF
