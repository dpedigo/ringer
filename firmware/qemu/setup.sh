#!/usr/bin/env bash
# setup.sh: fetch and build OpenIPC's qemu-bench (QEMU 10.2 with Novatek SoC
# models), the emulator boot.sh runs the camera's flash image on. boot.sh
# runs this before booting: it returns at once when the build matches the
# pinned commit, and otherwise (re)builds, several minutes, one run at a time.
#
# qemu-bench has no licence, so it isn't part of this repo: it is cloned at
# a pinned commit into work/qemu-bench (gitignored) and built there. Its own
# qemu/setup.sh clones QEMU, adds the models and builds them.
#
# libslirp (user-mode networking, for SSH and the ports boot.sh forwards) and
# x264 (the H.26x encoder model then codes real H.264) are built into
# work/qemu-bench/deps when pkg-config can't find them.
# Needs: git, a C toolchain, ninja, pkg-config, python3, glib2 and pixman
# headers.
set -euo pipefail
commit=1b906dd7c615ca9d479cd586665b4346e9cf8515
here="$(cd "$(dirname "$0")" && pwd)"
bench="$(cd "$here/.." && pwd)/work/qemu-bench"
deps="$bench/deps"
log="$bench/build.log"
qemu="$bench/qemu-src/build/qemu-system-arm"
# What the last successful build was made from.
stamp="$bench/.built"
current() { [ -x "$qemu" ] && [ "$(cat "$stamp" 2>/dev/null)" = "$commit" ]; }
current && exit 0
mkdir -p "$(dirname "$bench")"
exec 9> "$bench.lock"
flock 9
current && exit 0
rm -f "$stamp"

if [ ! -d "$bench/.git" ]; then
    git clone -q https://github.com/OpenIPC/qemu-bench.git "$bench"
fi
git -C "$bench" fetch -q origin "$commit" 2>/dev/null || true
git -C "$bench" checkout -q "$commit"

export PKG_CONFIG_PATH="$deps/prefix/lib/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
mkdir -p "$deps"
if ! pkg-config --exists slirp || ! pkg-config --exists x264; then
    [ -x "$deps/venv/bin/meson" ] || {
        python3 -m venv "$deps/venv"
        "$deps/venv/bin/pip" -q --disable-pip-version-check install meson
    }
fi
if ! pkg-config --exists slirp; then
    echo "setup.sh: building libslirp"
    rm -rf "$deps/libslirp"
    git -c advice.detachedHead=false clone -q --depth 1 --branch v4.9.1 \
        https://gitlab.freedesktop.org/slirp/libslirp.git "$deps/libslirp"
    (cd "$deps/libslirp" &&
        "$deps/venv/bin/meson" setup build --prefix="$deps/prefix" \
            --libdir=lib -Ddefault_library=static > /dev/null &&
        ninja -C build install > /dev/null)
fi
if ! pkg-config --exists x264; then
    echo "setup.sh: building x264"
    rm -rf "$deps/x264"
    git clone -q --depth 1 https://code.videolan.org/videolan/x264.git "$deps/x264"
    (cd "$deps/x264" &&
        ./configure --prefix="$deps/prefix" --enable-static --enable-pic \
            --disable-cli --disable-asm > /dev/null &&
        make -j"$(nproc)" > /dev/null 2>&1 && make install > /dev/null)
fi

echo "setup.sh: building QEMU (several minutes; log in $log)"
if ! (cd "$bench" && bash qemu/setup.sh) > "$log" 2>&1; then
    # QEMU builds from a git checkout with -Werror, and newer glibc headers
    # trip it in the bundled libfdt (const-returning memchr): build without.
    echo "setup.sh: retrying without -Werror"
    (cd "$bench/qemu-src/build" &&
        ../configure --target-list=arm-softmmu,aarch64-softmmu,mipsel-softmmu \
            --disable-docs --disable-werror &&
        ninja -j"$(nproc)") >> "$log" 2>&1 ||
        { echo "setup.sh: build failed, see $log" >&2; exit 1; }
fi
"$qemu" -machine help | grep -q '^nt98566 ' ||
    { echo "setup.sh: $qemu has no nt98566 machine" >&2; exit 1; }
"$qemu" -M nt98566 -device nvt-media,help 2>/dev/null | grep -q 'x264=.*on' ||
    echo "setup.sh: warning: built without x264, the encoder writes filler"
echo "$commit" > "$stamp"
echo "setup.sh: built $qemu"
