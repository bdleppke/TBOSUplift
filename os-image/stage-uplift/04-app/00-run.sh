#!/bin/bash -e
# The uplift service itself. build.sh copies ONE of these into files/:
#   files/src/  the TBOSUplift source (CMake): built here, inside the image
#   files/bin/  a prebuilt aarch64 executable (built on a Trixie Pi against
#               the same phoenix6 version)
# Build tools are removed again; only the libraries the binary links stay.

BIN="${UPLIFT_BIN_NAME:-uplift}"
install -d "${ROOTFS_DIR}/opt/uplift"

if [ -f files/src/CMakeLists.txt ]; then
	rm -rf "${ROOTFS_DIR}/usr/src/uplift"
	install -d "${ROOTFS_DIR}/usr/src/uplift"
	cp -a files/src/. "${ROOTFS_DIR}/usr/src/uplift/"
	on_chroot << EOF
set -e
apt-mark showmanual | sort > /usr/src/uplift-manual-before
apt-get install -y --no-install-recommends build-essential cmake pkg-config \
	libgpiod-dev libsdl2-dev ${UPLIFT_EXTRA_BUILD_DEPS}
cmake -S /usr/src/uplift -B /usr/src/uplift-build -DCMAKE_BUILD_TYPE=Release
cmake --build /usr/src/uplift-build -j "\$(nproc)"
f="\$(find /usr/src/uplift-build -type f -name '${BIN}' -perm -u+x | head -n 1)"
if [ -z "\$f" ]; then
	echo "ERROR: the build made no executable named ${BIN} (set UPLIFT_BIN_NAME)"
	exit 1
fi
install -m 755 "\$f" /opt/uplift/${BIN}
# Build tools go back to 'auto' so autoremove takes them out below
apt-mark showmanual | sort | comm -13 /usr/src/uplift-manual-before - | xargs -r apt-mark auto
rm -rf /usr/src/uplift /usr/src/uplift-build /usr/src/uplift-manual-before
EOF
elif [ -f "files/bin/${BIN}" ]; then
	install -m 755 "files/bin/${BIN}" "${ROOTFS_DIR}/opt/uplift/${BIN}"
	on_chroot << EOF
set -e
apt-get install -y --no-install-recommends libgpiod3 libsdl2-2.0-0 ${UPLIFT_EXTRA_RUNTIME_DEPS}
# SDL2 stays only if the binary links it (checked below)
apt-mark auto libsdl2-2.0-0
EOF
elif [ "${ALLOW_NO_APP}" = "1" ]; then
	echo "WARNING: no uplift source or binary; building the OS without the service"
	exit 0
else
	echo "ERROR: no uplift source (files/src/CMakeLists.txt) or binary (files/bin/${BIN})"
	exit 1
fi

# Keep exactly the packages that own the libraries the binary links
on_chroot << EOF
set -e
B=/opt/uplift/${BIN}
missing="\$(ldd "\$B" | awk '/not found/ {print \$1}')"
if [ -n "\$missing" ]; then
	echo "ERROR: ${BIN} needs libraries that are not in the image:"
	echo "\$missing"
	echo "Add their packages to UPLIFT_EXTRA_RUNTIME_DEPS (or _BUILD_DEPS)."
	exit 1
fi
for lib in \$(ldd "\$B" | awk '\$2 == "=>" && \$3 ~ /^\// {print \$3}'); do
	dpkg -S "\$lib" 2>/dev/null || dpkg -S "\$(readlink -f "\$lib")" 2>/dev/null || true
done | cut -d: -f1 | tr ',' '\n' | tr -d ' ' | sed '/^$/d' | sort -u > /opt/uplift/.runtime-packages
xargs -r apt-mark manual < /opt/uplift/.runtime-packages
apt-get autoremove --purge -y
apt-get clean
echo "uplift links against packages:"
cat /opt/uplift/.runtime-packages
EOF
