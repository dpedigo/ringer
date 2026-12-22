#!/usr/bin/env python3
"""scene.py <out.raw> [--width W] [--height H] [--hold N] <image>...

Build an NVTS scene file for qemu-bench's sensor-image machine property from
one or more pictures: "NVTS", u32 LE width, height, frame count, hold, then
RGB888 frames, each scaled (aspect preserved, black letterbox) to W x H.  The
emulated sensor scales the scene to its capture size and samples it into RGGB
Bayer, replacing its test pattern.  Hold is the number of sensor frames each
picture stays on screen (30 = one second).  Images are decoded by ffmpeg."""

import argparse
import struct
import subprocess
import sys


def rgb_frame(path, width, height):
    vf = (
        f"scale={width}:{height}:force_original_aspect_ratio=decrease:"
        f"flags=lanczos,pad={width}:{height}:(ow-iw)/2:(oh-ih)/2:color=black"
    )
    out = subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-i",
            path,
            "-vf",
            vf,
            "-frames:v",
            "1",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-",
        ],
        check=True,
        stdout=subprocess.PIPE,
    ).stdout
    want = width * height * 3
    if len(out) != want:
        sys.exit(f"scene.py: {path}: ffmpeg produced {len(out)} bytes, want {want}")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out")
    ap.add_argument("images", nargs="+")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=960)
    ap.add_argument("--hold", type=int, default=30)
    a = ap.parse_args()
    if not (1 <= a.width <= 8192 and 1 <= a.height <= 8192):
        sys.exit("scene.py: bad scene size")
    if not (1 <= len(a.images) <= 64 and 1 <= a.hold <= 100000):
        sys.exit("scene.py: bad frame count or hold")
    with open(a.out, "wb") as f:
        f.write(b"NVTS")
        f.write(struct.pack("<4I", a.width, a.height, len(a.images), a.hold))
        f.writelines(rgb_frame(image, a.width, a.height) for image in a.images)


if __name__ == "__main__":
    main()
