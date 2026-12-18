#!/bin/bash -e
# Always start from a fresh copy of stage1. pi-gen keeps the work folder of a
# failed build, and reusing it would leave old packages and compilers behind.

if [ -d "${ROOTFS_DIR}" ]; then
	unmount "${ROOTFS_DIR}"
	rm -rf --one-file-system "${ROOTFS_DIR}"
fi
copy_previous
