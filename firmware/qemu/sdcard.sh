#!/usr/bin/env bash
# sdcard.sh <card.img>: make an empty SD card image for boot.sh --sd: 256 MB,
# one FAT32 partition labelled RINGER at 1 MiB, where mtools' @@1M finds it.
# Needs: sfdisk, dosfstools.
set -euo pipefail
[ $# -eq 1 ] || { echo "usage: sdcard.sh <card.img>" >&2; exit 1; }
truncate -s 256M "$1"
echo 'start=2048, type=c' | sfdisk -q "$1"
mkfs.fat -F 32 -n RINGER --offset 2048 "$1" > /dev/null
