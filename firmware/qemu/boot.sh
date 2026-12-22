#!/usr/bin/env bash
# boot.sh [--fresh] [--net] [--scene <image|dir>] [--sd <card.img>] <image.pak>
#         [seconds [command...]]
# boot.sh --make-sd <card.img>
#
# Boots a firmware update in qemu-bench's emulated NT98566, the doorbell's SoC:
# the update's own loader, U-Boot, kernel, rootfs and app, from an emulated
# SPI NAND laid out as on the camera (flash.py). The vendor drivers load, the
# sensor is an OS05A10 that sends a test pattern (or --scene's one or two
# pictures, a second each), and device, the router and the bridge run
# (AGENTS.md, "The emulated camera").
#
# The flash is work/qemu/flash.bin. Each boot writes the update into it and
# keeps para, sp and ext_para from the last run, as a camera keeps them
# across an update; --fresh erases them (a reset camera with no factory
# data). --net lets the camera reach the network (to adopt it in Protect);
# without it, it reaches only this host's forwarded ports.
#
# Emulator only, in the flash and not the image: a root shell on the serial
# console and the generated key (work/qemu/ssh/id_ed25519, made if missing, no
# passphrase) in root's authorized_keys. The AI models run.
# An image built with --ssh then takes
# `ssh -i work/qemu/ssh/id_ed25519 -p 2222 root@127.0.0.1`.
#
# With [seconds], runs each command in the serial shell after that long,
# then stops; without, runs until Ctrl-C. The console is logged to
# work/qemu/run/console.log.
# Forwarded: 127.0.0.1:2222 -> 22 (SSH), 8443 -> 443 (the bridge's adoption
# endpoint), 9000 -> 9000 (Baichuan). QEMU_TALKBACK_PORT also forwards that
# UDP port to the guest, for the bridge's talkback listener.
# --sd puts a card in the SD slot: the image, a raw disk, made when
# the file doesn't exist. --make-sd only makes one: 256 MB, empty, one FAT32
# partition labelled RINGER at 1 MiB, where mtools' @@1M finds it. The camera's device tree has the slot on the
# second host (mmc@f0500000, -drive index 1; the first is disabled), and it
# mounts the card at /mnt/sda as the camera does. Under 1 GB, Reolink's
# recorder doesn't record to it. Card detect (gpio171, H_GPIO 11, low with a
# card in) reads low with or without --sd: the camera always looks as if it
# has a card.
# Files go on and off it with mtools while the emulator isn't running:
# `../container.sh -p card.img -p file mcopy -i card.img@@1M file ::/ringer/recover/`.
# QEMU_AUDIO_WAV records the emulated audio codec's speaker output (TX1) to
# that WAV file.
# Needs podman or docker: it all runs in container.sh's container.
# QEMU_BENCH=<dir> runs a qemu-bench built there on the host instead, to work
# on qemu-bench; that needs python3, and ffmpeg for --scene.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
fw="$(cd "$here/.." && pwd)"
die() { echo "boot.sh: $*" >&2; exit 1; }
fresh=; net=restrict=on,; scene=; sd=; flags=()
while [ $# -gt 0 ]; do
    case "$1" in
        --fresh) fresh=--fresh; flags+=(--fresh); shift ;;
        --net) net=; flags+=(--net); shift ;;
        --sd)
            [ $# -ge 2 ] || die "--sd needs a card image"
            sd="$(realpath -m "$2")"; flags+=(--sd "$sd"); shift 2 ;;
        --make-sd)
            [ $# -eq 2 ] || die "--make-sd needs a card image, and nothing else"
            sd="$(realpath -m "$2")"
            [ -n "${RINGER_QEMU:-}" ] ||
                exec "$fw/container.sh" -p "$sd" "$here/boot.sh" --make-sd "$sd"
            truncate -s 256M "$sd"
            echo 'start=2048, type=c' | sfdisk -q "$sd"
            mkfs.fat -F 32 -n RINGER --offset 2048 "$sd" > /dev/null
            exit ;;
        --scene)
            [ $# -ge 2 ] || die "--scene needs an image or directory"
            scene="$2"
            [ -e "$scene" ] || scene="$here/scenes/$2"
            [ -e "$scene" ] || die "no scene $2"
            scene="$(realpath "$scene")"; flags+=(--scene "$scene"); shift 2 ;;
        *) break ;;
    esac
done
[ $# -ge 1 ] || { sed -n '2,/^[^#]/{/^#/p}' "$0"; exit 1; }
pak="$(realpath "$1")"; shift
command=("$@")
secs=-; [ $# -ge 1 ] && { secs=$1; shift; }

# QEMU_FLASH, QEMU_RUN_DIR, QEMU_PIDFILE and QEMU_*_PORT let parallel runs
# (tests) use their own flash, console and host port forwards without
# touching the default ones.
pidfile="$(realpath -m "${QEMU_PIDFILE:-$fw/work/qemu/qemu.pid}")"
run="$(realpath -m "${QEMU_RUN_DIR:-$fw/work/qemu/run}")"
flash="$(realpath -m "${QEMU_FLASH:-$fw/work/qemu/flash.bin}")"
audio_wav="${QEMU_AUDIO_WAV:+$(realpath -m "$QEMU_AUDIO_WAV")}"
dbkey="$(realpath -m "${QEMU_DROPBEAR_HOST_KEY:-$fw/work/qemu/ssh/dropbear_host_key}")"

if [ -n "${QEMU_BENCH:-}" ]; then
    # Before this commit the AI engines refuse some of the models' jobs:
    # device's AI post-processor then overflows into the stream buffer objects
    # and the encoder crashes.
    ai=834c7c9ed008d5811a5876797cea19cd7816449c
    git -C "$QEMU_BENCH" merge-base --is-ancestor $ai HEAD 2>/dev/null ||
        die "$QEMU_BENCH is older than qemu-bench ${ai:0:7}"
    qemu="$QEMU_BENCH/qemu-src/build/qemu-system-arm"
elif [ -n "${RINGER_QEMU:-}" ]; then
    qemu="$RINGER_QEMU"     # in the container
else
    export QEMU_PIDFILE="$pidfile" QEMU_RUN_DIR="$run" QEMU_FLASH="$flash" \
        QEMU_AUDIO_WAV="$audio_wav" QEMU_DROPBEAR_HOST_KEY="$dbkey"
    opts=()
    for f in "$pak" "$pidfile" "$run" "$flash" "$audio_wav" "$dbkey" "$sd" "$scene"; do
        [ -z "$f" ] || opts+=(-p "$f")
    done
    for v in $(compgen -e QEMU_) RINGER_RUST_LOG; do
        [ -z "${!v:-}" ] || opts+=(-e "$v")
    done
    exec "$fw/container.sh" "${opts[@]}" "$here/boot.sh" "${flags[@]}" "$pak" "${command[@]}"
fi
[ -x "$qemu" ] || die "no emulator at $qemu"

key="$fw/work/qemu/ssh/id_ed25519"
if [ ! -f "$key" ]; then
    mkdir -p "$(dirname "$key")"
    ssh-keygen -q -t ed25519 -N '' -C ringer-qemu -f "$key"
fi
# A dropbear-format host key for the emulated camera. On a fresh flash the
# guest kernel's CRNG can be unseeded, so making the key on the camera
# (dropbear -R, at the first connection) blocks in getrandom(): make one here
# and give it to dropbear with -r.
if [ ! -s "$dbkey" ] && command -v dropbearkey > /dev/null; then
    mkdir -p "$(dirname "$dbkey")"
    dropbearkey -t ed25519 -f "$dbkey" > /dev/null 2>&1 || true
fi

ssh_port="${QEMU_SSH_PORT:-2222}"
adopt_port="${QEMU_ADOPT_PORT:-8443}"
bc_port="${QEMU_BC_PORT:-9000}"
talkback_port="${QEMU_TALKBACK_PORT:-}"
# A boot.sh killed outright leaves its qemu running on the flash: stop it
# before writing the flash again.
old=$(cat "$pidfile" 2> /dev/null || true)
if [ -n "$old" ] && grep -qa qemu-system "/proc/$old/cmdline" 2> /dev/null &&
        kill "$old"; then
    echo "boot.sh: stopped the last run's qemu"
    sleep 1
fi
rm -rf "$run"; mkdir -p "$run"
# The emulator-only changes, in a copy of the update's rootfs.
"$fw/pakfs.sh" unpack "$pak" "$run/pak" > /dev/null
root=$(echo "$run"/pak/rootfs_tree/*/rootfs)
echo '::respawn:-/bin/sh' >> "$root/etc/inittab"
install -d -m 700 "$root/root" "$root/root/.ssh"
cat "$key.pub" >> "$root/root/.ssh/authorized_keys"
chmod 600 "$root/root/.ssh/authorized_keys"
# The bridge logs its protocol traffic in full at debug by default; an
# override goes in the image's config as `log`. dropbear takes the host key
# made above, if there is one.
if [ -n "${RINGER_RUST_LOG:-}" ]; then
    install -d -m 755 "$root/etc/ringer"
    cfg="$root/etc/ringer/ringer.toml"
    if [ -s "$cfg" ] && [ -n "$(tail -c 1 "$cfg")" ]; then
        printf '\n' >> "$cfg"
    fi
    printf 'log = "%s"\n' "$RINGER_RUST_LOG" >> "$cfg"
fi
inittab="$root/etc/inittab"
ssh_line='::respawn:/usr/libexec/ringer/dropbear -F -R -p 22'
# A stock image has no dropbear line: it boots unchanged but for the shell.
if [ -s "$dbkey" ] && grep -qxF "$ssh_line" "$inittab"; then
    install -m 600 "$dbkey" "$root/etc/ringer/emulator_host_key"
    sed -i "s|^$ssh_line\$|$ssh_line -r /etc/ringer/emulator_host_key|" "$inittab"
fi
if [ -n "${QEMU_FRESH_SYNC:-}" ]; then
    # For a fresh-flash prep boot: wait for the router to create para's config
    # files, flush them and tell the host (the fresh boot has no network, so
    # the test cannot SSH in to run sync).
    echo '(while [ ! -f /mnt/para/service.cfg ] || [ ! -f /mnt/para/usr_v2.cfg ] || [ ! -f /mnt/para/link.cfg ]; do sleep 1; done; sleep 25; sync; echo FRESH_SYNC_DONE) &' \
        >> "$root/etc/init.d/start_app"
fi
# The flash takes sections, not a .pak: swap in the rebuilt rootfs.
"$fw/pakfs.sh" repack "$pak" "$run/pak" > /dev/null
mv "$run/pak/new_rootfs.bin" "$run/pak/sections/06_rootfs.bin"
python3 -I "$here/flash.py" "$run/pak/sections" "$flash" $fresh

fwd=hostfwd=tcp:127.0.0.1:$ssh_port-:22,hostfwd=tcp:127.0.0.1:$adopt_port-:443
fwd=$fwd,hostfwd=tcp:127.0.0.1:$bc_port-:9000
if [ -n "$talkback_port" ]; then
    fwd=$fwd,hostfwd=udp:127.0.0.1:$talkback_port-:$talkback_port
fi
# --scene: a picture, or a directory of one or two, letterboxed to 1280x960 as
# the PPMs that replace the sensor's test pattern; two alternate every second.
# A bare name is a directory in qemu/scenes/.
scene_args=()
if [ -n "$scene" ]; then
    if [ -d "$scene" ]; then
        scene_imgs=("$scene"/*)
    else
        scene_imgs=("$scene")
    fi
    [ ${#scene_imgs[@]} -le 2 ] || die "$scene has more than two pictures"
    for i in "${!scene_imgs[@]}"; do
        ffmpeg -nostdin -v error -i "${scene_imgs[i]}" -frames:v 1 -pix_fmt rgb24 \
            -vf "scale=1280:960:force_original_aspect_ratio=decrease:flags=lanczos,pad=1280:960:(ow-iw)/2:(oh-ih)/2:color=black" \
            "$run/scene$i.ppm" || die "converting ${scene_imgs[i]} failed"
    done
    scene_args=(-global "nvt-media.picture=$run/scene0.ppm")
    if [ ${#scene_imgs[@]} -eq 2 ]; then
        scene_args+=(-global "nvt-media.picture-alt=$run/scene1.ppm"
            -global nvt-media.picture-period=1)
    fi
fi
# The doorbell's U-Boot reads its reset key on C_GPIO 14, active low behind
# a pull-up; at 0 it erases para. The watchdog resets the SoC as on the
# camera (router stops feeding it once every module has exited for a firmware
# update, and U-Boot then installs it); QEMU_WATCHDOG=none ignores it.
machine="nt98566,sensor=os05a10,flash-file=$flash"
sd_args=()
if [ -n "$sd" ]; then
    if [ ! -e "$sd" ]; then
        "$here/boot.sh" --make-sd "$sd" || die "making the SD card $sd failed"
        echo "boot.sh: made an empty SD card $sd"
    fi
    sd_args=(-drive "file=$sd,if=sd,index=1,format=raw")
fi
audio_args=()
if [ -n "$audio_wav" ]; then
    audio_args=(-audiodev "wav,id=snd,path=$audio_wav")
    machine="$machine,audiodev=snd"
fi
"$qemu" -M "$machine" "${scene_args[@]}" "${audio_args[@]}" "${sd_args[@]}" \
    -global nvt-gpio.pull-up=14 -action "watchdog=${QEMU_WATCHDOG:-reset}" \
    -nic "user,${net}$fwd" \
    -chardev "socket,id=con,path=$run/console.sock,server=on,wait=off" \
    -serial chardev:con -monitor "unix:$run/monitor.sock,server=on,wait=off" \
    -display none -d unimp,guest_errors -D "$run/qemu.log" -pidfile "$pidfile" &
qemu_pid=$!
trap 'kill $qemu_pid 2>/dev/null' EXIT
[ "$secs" = - ] && echo "boot.sh: running; console in $run/console.log, Ctrl-C stops"
python3 -I "$here/console.py" "$run/console.sock" "$run/console.log" "$secs" "$@"
echo "boot.sh: console log in $run/console.log"
