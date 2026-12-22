#!/usr/bin/env bash
# sandbox.sh <command...>: run a command in a sandbox laid out like the camera:
# its own /dev (bus sockets live there), /run, /mnt, network and SysV IPC, with the extracted app
# partition (executable copy) read-only at /mnt/app and scratch /mnt/para and /mnt/tmp. Inside,
# `arm.sh <binary>` runs a firmware binary under qemu-arm with its own libraries.
#
#   sandbox.sh --prepare    only unpack the firmware and make work/app-x
#
# The firmware is the first .pak in fw/ (or REOLINK_PAK), unpacked into work/
# when that has none yet, or when the .pak's name or size differs from the one
# unpacked there.
# bwrap, qemu-arm and the MTD shim are in the emulator's container
# (container.sh), where this runs; the sandbox's other files, the command
# included, are the host's.
set -e
here=$(cd "$(dirname "$0")" && pwd)
work=$(cd "$here/.." && pwd)/work
# The first of the arguments (a glob's matches) that is a directory.
first() { for d in "$@"; do [ -d "$d" ] && echo "$d" && return; done; }
if [ -z "${RINGER_QEMU:-}" ]; then
  opts=(--sandbox)
  [ -z "${REOLINK_PAK:-}" ] || opts+=(-p "$(realpath "$REOLINK_PAK")")
  if [ -n "${BUS_STATE:-}" ]; then
    BUS_STATE=$(realpath -m "$BUS_STATE")
    export BUS_STATE
    opts+=(-p "$BUS_STATE")
  fi
  exec "$here/../container.sh" "${opts[@]}" "$here/sandbox.sh" "$@"
fi
prepare=false
[ "${1:-}" = --prepare ] && { prepare=true; shift; }

pak=${REOLINK_PAK:-}
if [ -z "$pak" ]; then
  for f in "$here"/../fw/*.pak; do [ -f "$f" ] && pak=$f && break; done
fi
unpacked() {
  [ -n "$(first "$work"/rootfs_tree/*/rootfs)" ] &&
    [ -n "$(first "$work"/app_tree/*/app)" ] &&
    { [ -z "$pak" ] || [ ! -f "$work/.unpacked" ] ||
      [ "$(cat "$work/.unpacked")" = "$(basename "$pak") $(wc -c < "$pak")" ]; }
}
if ! unpacked; then
  [ -n "$pak" ] || { echo "sandbox.sh: no stock .pak in fw/ (or REOLINK_PAK)" >&2; exit 1; }
  mkdir -p "$work"
  # One unpack at a time (parallel tests); the lock is let go before bwrap.
  exec 9> "$work/.unpack.lock"
  flock 9
  if ! unpacked; then
    echo "sandbox.sh: unpacking $pak into $work" >&2
    rm -rf "$work/rootfs_tree" "$work/app_tree" "$work/sections" "$work/app-x" "$work/.unpacked"
    SECTION="6 7" "$here/../pakfs.sh" unpack "$pak" "$work" >&2
    echo "$(basename "$pak") $(wc -c < "$pak")" > "$work/.unpacked"
  fi
  exec 9>&-
fi
rootfs=$(first "$work"/rootfs_tree/*/rootfs)
tree=$(first "$work"/app_tree/*/app)
# The extracted app tree has no execute bits, and qemu-arm won't run a file
# without them ("Exec format error"): use a copy with them set.
app="$work/app-x"
if [ ! -d "$app" ] || [ "$tree" -nt "$app" ]; then
  mkdir -p "$app"
  cp -a "$tree"/. "$app"/
  for f in "$app"/*; do
    [ -f "$f" ] && head -c 4 "$f" | grep -q ELF && chmod +x "$f"
  done
  touch "$app"
fi
$prepare && exit 0
state=${BUS_STATE:-$work/bus-state}
mkdir -p "$state/para" "$state/tmp"
export ROOTFS="$rootfs"
if [ "${FAKE_MTD:-0}" = 1 ]; then
  # The stock upgrade/cgiserver probe /proc/mtd and ioctl /dev/mtd12. Give
  # them a fake download partition and an LD_PRELOAD shim, never real flash.
  cp /opt/sandbox/mtdshim.so "$state/tmp/mtdshim.so"
  mkdir -p "$state/proc"
  printf 'dev: size erasesize name\nmtd12: 03b00000 00020000 "download"\n' \
    > "$state/proc/mtd"
  printf 'rootfs / rootfs ro 0 0\n/dev/root /mnt/app ubifs ro 0 0\n' \
    > "$state/proc/mounts"
  printf 'none /mnt/para ubifs rw 0 0\nnone /mnt/tmp tmpfs rw 0 0\n' \
    >> "$state/proc/mounts"
  truncate -s 59M "$state/mtd12"
fi
set -- --die-with-parent --unshare-pid --unshare-net --unshare-ipc --chdir /mnt/app "$@"
set -- --ro-bind "$app" /mnt/app --bind "$state/para" /mnt/para \
  --bind "$state/tmp" /mnt/tmp --ro-bind /opt/sandbox /mnt/sandbox \
  --setenv PATH "/mnt/sandbox:$HOST_PATH" "$@"
set -- --tmpfs /run --tmpfs /mnt "$@"
if [ "${FAKE_MTD:-0}" = 1 ]; then
  set -- --bind "$state/mtd12" /dev/mtd12 "$@"
fi
set -- --dev /dev "$@"
if [ "${FAKE_MTD:-0}" = 1 ]; then
  set -- --ro-bind "$state/proc" /proc "$@"
fi
# As an ordinary user, whoever the container runs as.
set -- --unshare-user --uid 1000 --gid 1000 --cap-drop ALL --ro-bind /host / "$@"
exec bwrap "$@"
