#!/bin/sh
# arm.sh <binary> [args]: run a firmware binary under qemu-arm (inside sandbox.sh).
# qemu loads the camera's dynamic loader itself. (Starting the loader by hand
# puts it inside device's address range, 0x10000-0x845000, and device crashes.)
set -- -E "LD_LIBRARY_PATH=/mnt/app:$ROOTFS/lib:$ROOTFS/usr/lib" "$@"
if [ -n "${GUEST_LD_PRELOAD:-}" ]; then
  set -- -E "LD_PRELOAD=$GUEST_LD_PRELOAD" "$@"
fi
set -- -L "$ROOTFS" "$@"
exec qemu-arm "$@"
