#!/usr/bin/env python3
"""flash.py <sections> <flash.bin> [--fresh]: lay a firmware update's sections
(pakler -e) out as the doorbell's 128 MiB SPI NAND, data only, the image
qemu-bench's nt98566 takes as flash-file= (a Winbond W25N01GV).

Partitions are camera.dts's. The update has
no uenv, para, sp or ext_para: unless --fresh, they are kept from <flash.bin>
when it exists, as a camera keeps them across a firmware update. Fresh, they
are erased, like a camera after a factory reset (para) with no factory data
(sp, ext_para)."""

import os
import sys
from pathlib import Path

MiB = 1 << 20
SIZE = 128 * MiB
# name: (offset, size, section file or None)
PARTS = {
    "loader": (0x00000000, 0x040000, "00_loader.bin"),
    "fdt": (0x00040000, 0x040000, "01_fdt.bin"),
    "fdt.restore": (0x00080000, 0x040000, "01_fdt.bin"),
    "uboot": (0x000C0000, 0x180000, "03_uboot.bin"),
    "uenv": (0x00240000, 0x040000, None),
    "kernel": (0x00280000, 0x480000, "05_kernel.bin"),
    "rootfs": (0x00700000, 0x2000000, "06_rootfs.bin"),
    "app": (0x02700000, 0x1500000, "07_app.bin"),
    "para": (0x03C00000, 0x800000, None),
    "sp": (0x04400000, 0x080000, None),
    "ext_para": (0x04480000, 0x080000, None),
    "download": (0x04500000, 0x3B00000, None),
}
# para: writable config at /mnt/para, kept across updates, wiped by a factory
# reset. sp: static parameters (CSPS + XML + CEPS: UID, UID key, RSA key,
# body code, test data) that `factory` writes in production; `router` makes
# a default if it's blank, and `device` needs it. download: update staging.
KEEP = ("uenv", "para", "sp", "ext_para")


def main():
    args = [a for a in sys.argv[1:] if a != "--fresh"]
    fresh = "--fresh" in sys.argv[1:]
    if len(args) != 2:
        sys.exit(__doc__)
    sections, out = args
    old = None
    if not fresh and os.path.exists(out):
        old = Path(out).read_bytes()
        if len(old) != SIZE:
            sys.exit(f"flash.py: {out} is not {SIZE} bytes; use --fresh")
    img = bytearray(b"\xff" * SIZE)
    for name, (off, size, sec) in PARTS.items():
        if sec:
            data = Path(sections, sec).read_bytes()
            if len(data) > size:
                sys.exit(f"flash.py: {sec} ({len(data)} bytes) overflows {name}")
            img[off : off + len(data)] = data
        elif old and name in KEEP:
            img[off : off + size] = old[off : off + size]
    tmp = out + ".tmp"
    with open(tmp, "wb") as f:
        f.write(img)
    os.replace(tmp, out)
    print(f"flash.py: {out} ({'fresh' if not old else 'kept ' + ', '.join(KEEP)})")


main()
