#!/bin/bash -e
# Wi-Fi access point (WIFI_AP=1): hostapd + systemd-networkd's DHCP server on
# wlan0, 10.42.0.1/24. No internet, no routing. The firewall blocks everything
# on wlan0 except DHCP, ping and the ports opened in config.

if [ "${WIFI_AP}" != "1" ]; then
	printf '\n# No Wi-Fi (WIFI_AP=0)\ndtoverlay=disable-wifi\n' >> "${ROOTFS_DIR}/boot/firmware/config.txt"
	exit 0
fi

SSH_PKG=""
PORTS="${WIFI_OPEN_PORTS}"
if [ "${WIFI_SSH}" = "1" ]; then
	SSH_PKG="openssh-server"
	PORTS="22 ${PORTS}"
fi

# Before the packages: hostapd masks its service if it has no config.
# The config holds the Wi-Fi password, so only root can read it.
install -d "${ROOTFS_DIR}/etc/hostapd"
install -m 600 files/hostapd.conf "${ROOTFS_DIR}/etc/hostapd/hostapd.conf"
{
	printf 'ssid=%s\n' "${WIFI_SSID}"
	printf 'wpa_passphrase=%s\n' "${WIFI_PASS}"
	printf 'country_code=%s\n' "${WIFI_COUNTRY}"
	printf 'channel=%s\n' "${WIFI_CHANNEL}"
} >> "${ROOTFS_DIR}/etc/hostapd/hostapd.conf"

on_chroot << EOF2
set -e
apt-get install -y --no-install-recommends hostapd firmware-brcm80211 wireless-regdb iw nftables ${SSH_PKG}
apt-get clean
EOF2

install -d "${ROOTFS_DIR}/etc/systemd/network" "${ROOTFS_DIR}/etc/systemd/system/hostapd.service.d"
install -m 644 files/80-wlan.link "${ROOTFS_DIR}/etc/systemd/network/80-wlan.link"
install -m 644 files/80-wlan0.network "${ROOTFS_DIR}/etc/systemd/network/80-wlan0.network"
install -m 644 files/hostapd-tbos.conf "${ROOTFS_DIR}/etc/systemd/system/hostapd.service.d/tbos.conf"

ALLOW=""
for p in ${PORTS}; do
	case "$p" in *[!0-9]*) echo "ERROR: WIFI_OPEN_PORTS: '$p' is not a port number"; exit 1 ;; esac
	ALLOW="${ALLOW:+${ALLOW}, }$p"
done
if [ -n "${ALLOW}" ]; then
	sed "s/^\(\t*\)#@TCP_PORTS@/\1tcp dport { ${ALLOW} } accept/" files/nftables.conf > "${ROOTFS_DIR}/etc/nftables.conf"
else
	sed '/#@TCP_PORTS@/d' files/nftables.conf > "${ROOTFS_DIR}/etc/nftables.conf"
fi
chmod 755 "${ROOTFS_DIR}/etc/nftables.conf"

# Raspberry Pi OS blocks Wi-Fi until a country is set: set it and unblock
sed -i "s/\$/ cfg80211.ieee80211_regdom=${WIFI_COUNTRY}/" "${ROOTFS_DIR}/boot/firmware/cmdline.txt"
echo 0 > "${ROOTFS_DIR}/var/lib/systemd/rfkill/platform-fe300000.mmcnr:wlan"

on_chroot << EOF2
set -e
nft -c -f /etc/nftables.conf || echo "WARNING: could not check the firewall rules here (normal in some build hosts)"
systemctl unmask hostapd.service
systemctl enable hostapd.service nftables.service
if [ "${WIFI_SSH}" = "1" ]; then
	# Each board makes its own host keys on first boot (tbos-firstboot)
	rm -f /etc/ssh/ssh_host_*
	mkdir -p /etc/systemd/system/ssh.service.d
	printf '[Unit]\nAfter=tbos-firstboot.service\n' > /etc/systemd/system/ssh.service.d/tbos.conf
	systemctl enable ssh.service
fi
EOF2
