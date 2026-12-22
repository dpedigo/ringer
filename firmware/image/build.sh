#!/usr/bin/env bash
# build.sh: make a firmware update (.pak) that runs ringer on the camera.
#
#   build.sh [--ssh <key.pub>] [--config <ringer.toml>] [--cert <pem>]
#            <stock.pak> [<out.pak>]
#
# The default <out.pak> is <board>.ringer.pak in the current directory, the
# board being the stock file name's first field (DB_566128M5MP_W). The
# camera's updater checks only the name: <board>.<version>.pak, refusing the
# version it has installed, and "ringer" is never one
# (bridge/src/reolink/upgrade.rs).
#
# The image starts from the stock update, changes the rootfs (section 6) and
# removes the vendor web/RTSP stack and unused services from the app
# (section 7). It removes cloud, push, netclient, ftp, onvif, netserver,
# factory, nginx, cgiserver.cgi, spawn-fcgi and rtsp (their start_app lines
# and binaries):
# they are unused by the bridge, and router's watchdog is only fed once every
# /mnt/app binary it knows has registered on the bus, so leaving a binary
# while not starting it resets the camera.
#   /usr/bin/ringer        the ARMv7 build (built here)
#   /usr/bin/ringer-device supervises device (starts it as start_app did,
#                               restarts it when it exits)
#   /etc/ringer/           --config as ringer.toml and --cert as
#                               cert.pem, if given (without a config the
#                               bridge uses its defaults)
#   /etc/init.d/start_app       starts ringer-device; cloud, push,
#                               netclient, ftp, onvif, netserver, factory, rtsp
#                               and cgiserver no longer start
#   /etc/inittab                init starts ringer and dropbear after
#                               start_app, and restarts them when they exit
#   /mnt/app                    those binaries and nginx/spawn-fcgi removed, so
#                               device cannot start nginx, 443 stays free and
#                               the Reolink app's port (9000) is closed
# On the bench camera, once adopted, only SSH (TCP 22) and the talkback port
# (UDP 7004) listen, and the rootfs uses 170 of its 239 erase blocks.
#
# Every image runs an SSH server (dropbear, port 22; built here with
# dropbear.sh the first time) that lets in root with one public key, and only with a key:
# --ssh <key.pub>, else a key pair generated in work/qemu/ssh/id_ed25519 (no
# passphrase) if missing, the same one the emulator uses.
#
# The certificate is the camera's identity in Protect. The bridge makes one on
# the camera at first start and keeps it in /mnt/para/ringer/ with the
# adoption. --cert is for a camera adopted with a certificate from an image:
# Protect pinned it, and a new one needs a new adoption.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
die() { echo "build.sh: $*" >&2; exit 1; }

pubkey='' config='' cert=''
while [ $# -gt 0 ]; do
    case "$1" in
        --ssh|--config|--cert)
            [ $# -ge 2 ] || die "$1 needs a file"
            [ -f "$2" ] || die "$1: no file $2"
            f="$(realpath "$2")"
            case "$1" in
                --ssh) pubkey=$f ;;
                --config) config=$f ;;
                --cert) cert=$f ;;
            esac
            shift 2 ;;
        --*) die "unknown option $1" ;;
        *) break ;;
    esac
done
[ $# -eq 1 ] || [ $# -eq 2 ] || { sed -n '2,/^[^#]/{/^#/p}' "$0"; exit 1; }
pak="$(realpath "$1")"
out="$(realpath -m "${2:-$(basename "$pak" | cut -d. -f1).ringer.pak}")"
[ -f "$pak" ] || die "no stock update at $pak"

# Everything below runs in the build container (Containerfile), so the host
# needs only podman or docker. Outside it: build the image if this
# Containerfile/requirements.txt hasn't been built yet, then run this script
# in it, with the repository and the directories of the files given mounted
# at the same paths, so every path means the same inside.
if [ -z "${RINGER_BUILD_CONTAINER:-}" ]; then
    engine=$(command -v podman || command -v docker) || die "needs podman or docker"
    tag="ringer-build:$(cat "$here/Containerfile" "$repo/firmware/requirements.txt" |
        { sha256sum 2>/dev/null || shasum -a 256; } | cut -c1-12)"
    if ! "$engine" image inspect "$tag" > /dev/null 2>&1; then
        log="$repo/firmware/work/build-container.log"
        mkdir -p "$(dirname "$log")"
        echo "build.sh: making the build container $tag (once; a few minutes)"
        "$engine" build -t "$tag" -f "$here/Containerfile" "$repo/firmware" > "$log" 2>&1 ||
            { tail -20 "$log" >&2; die "making the build container failed (log: $log)"; }
    fi
    mounts=(-v "$repo:$repo") seen=" $repo "
    for f in "$pak" "$out" "$pubkey" "$config" "$cert" "${IMAGE_WORK:-}"; do
        [ -n "$f" ] || continue
        d=$(dirname "$f")
        mkdir -p "$d"
        case "$d/" in "$repo"/*) continue ;; esac
        case "$seen" in *" $d "*) continue ;; esac
        mounts+=(-v "$d:$d") seen+="$d "
    done
    # Rootless podman maps the container's root to you; docker needs telling.
    as=()
    [ "$(basename "$engine")" = docker ] && as=(--user "$(id -u):$(id -g)" -e HOME=/tmp)
    args=()
    [ -n "$pubkey" ] && args+=(--ssh "$pubkey")
    [ -n "$config" ] && args+=(--config "$config")
    [ -n "$cert" ] && args+=(--cert "$cert")
    exec "$engine" run --rm --security-opt label=disable "${mounts[@]}" "${as[@]}" \
        -e CARGO_HOME="$repo/firmware/work/cargo-home" \
        ${IMAGE_WORK:+-e "IMAGE_WORK=$IMAGE_WORK"} -w "$repo" "$tag" \
        "$here/build.sh" "${args[@]}" "$pak" "$out"
fi

# The bridge and dropbear are built here when needed: cargo makes the
# bridge's build a no-op when nothing changed.
(cd "$repo/bridge" && cargo build --locked --quiet --release --target armv7-unknown-linux-musleabihf) ||
    die "building the bridge failed"
bin="$repo/bridge/target/armv7-unknown-linux-musleabihf/release/ringer"
# ELF, 32-bit, little-endian, machine 40 (ARM).
[ "$(head -c 6 "$bin" | od -An -tx1 | tr -d ' ')" = 7f454c460101 ] &&
    [ "$(od -An -tu2 -j18 -N2 "$bin" | tr -d ' ')" = 40 ] ||
    die "$bin is not a 32-bit ARM ELF"

dropbear="$here/../work/dropbearmulti"
if [ -z "$pubkey" ]; then
    keydir="$repo/firmware/work/qemu/ssh"
    if [ ! -f "$keydir/id_ed25519.pub" ]; then
        mkdir -p "$keydir"
        command -v ssh-keygen > /dev/null || die "no --ssh and ssh-keygen not found to make the default key"
        ssh-keygen -q -t ed25519 -N '' -C ringer-qemu -f "$keydir/id_ed25519"
        echo "build.sh: generated default SSH key $keydir/id_ed25519"
    fi
    pubkey="$(realpath "$keydir/id_ed25519.pub")"
    echo "build.sh: SSH key $pubkey (generated key)"
fi
# Its host key path is compiled in; one built for other paths can't load or
# make a key on the camera and closes every connection.
if [ ! -f "$dropbear" ] || ! grep -aqF /mnt/para/ringer/ssh_host_ed25519_key "$dropbear"; then
    "$here/dropbear.sh" || die "building dropbear failed"
fi
grep -qE '^(ssh-ed25519|ssh-rsa|ecdsa-sha2-nistp[0-9]+|sk-ssh-ed25519@openssh.com) ' "$pubkey" ||
    die "$pubkey is not an SSH public key"

# IMAGE_WORK lets parallel builds/tests use their own scratch directory.
work="${IMAGE_WORK:-$here/../work/image}"
rm -rf "$work"
# Unpacked as root (rootless podman), the rootfs keeps the image's owners
# (its /root is uid 1013), which outside the container are other users' and
# can't be deleted: give the tree back to the repository's owner.
[ "$(id -u)" != 0 ] || trap 'chown -R --reference="$repo" "$work" 2>/dev/null || true' EXIT
SECTION="6 7" "$here/../pakfs.sh" unpack "$pak" "$work" > /dev/null
root=$(echo "$work"/rootfs_tree/*/rootfs)
[ -d "$root" ] || die "no rootfs in $pak"
app=$(echo "$work"/app_tree/*/app)
[ -d "$app" ] || die "no app in $pak"
# The image is named after the stock file, and that name is all that keeps it
# off another model (install.py, bridge/src/reolink/upgrade.rs).
board=$(basename "$pak" | cut -d. -f1)
grep -qE "(^|[[:space:]])board_type=\"$board\"" "$app/dvr.xml" ||
    die "$(basename "$pak") is not firmware for the board it is named after ($board): use Reolink's file name"

install -m 755 "$bin" "$root/usr/bin/ringer"
install -m 755 "$here/ringer-device" "$root/usr/bin/ringer-device"
lib="$root/usr/libexec/ringer"
install -D -m 755 "$dropbear" "$lib/dropbearmulti"
# The multi-call binary picks the program by its name.
for name in dropbear dropbearkey; do ln -sf dropbearmulti "$lib/$name"; done
# scp runs through the login shell's PATH; the camera has none of its own.
[ -e "$root/usr/bin/scp" ] && die "the rootfs already has /usr/bin/scp"
ln -s ../libexec/ringer/dropbearmulti "$root/usr/bin/scp"
# dropbear ignores keys under a home or .ssh others can write to.
chmod 700 "$root/root"
install -d -m 700 "$root/root/.ssh"
install -m 600 "$pubkey" "$root/root/.ssh/authorized_keys"
install -d -m 755 "$root/etc/ringer"
[ -z "$config" ] || install -m 600 "$config" "$root/etc/ringer/ringer.toml"
[ -z "$cert" ] || install -m 600 "$cert" "$root/etc/ringer/cert.pem"

# start_app: supervise device (nothing in the stock image restarts it). Unused
# services are dropped
# by removing both their start_app line and their binary: router builds its
# expected-module list from /mnt/app/<name>, and withholds the /dev/watchdog
# feed while any expected module has not registered on the bus (180 s grace
# plus the 60 s timeout is the ~4 minute reset). Removing the binary removes
# it from that list. rtsp and the web stack are dropped too (device itself
# starts nginx if /mnt/app/nginx exists).
start="$root/etc/init.d/start_app"
device_start='(sleep 3; echo 3 > /proc/sys/vm/drop_caches; free; ./device) &'
[ "$(grep -Fxc -- "$device_start" "$start")" = 1 ] ||
    die "start_app: expected the stock device start line"
sed -i 's|^(sleep 3; echo 3 > /proc/sys/vm/drop_caches; free; ./device) &$|/usr/bin/ringer-device \&|' "$start"
grep -Fqx -- '/usr/bin/ringer-device &' "$start" ||
    die "start_app: could not replace the device start line"
# Started by their own start_app line; the web stack by the nginx block.
started="cloud push netclient ftp onvif netserver factory rtsp"
removed="$started nginx cgiserver.cgi spawn-fcgi"
for name in $started; do
    [ "$(grep -cx "\./$name &" "$start")" = 1 ] ||
        die "start_app: expected one './$name &' line"
    sed -i "s|^\./$name &\$|# ./$name \& (off: ringer)|" "$start"
done
grep -qx 'if \[ -f "/mnt/app/nginx" \]; then' "$start" ||
    die "start_app: expected the nginx/cgiserver block"
sed -i 's|^if \[ -f "/mnt/app/nginx" \]; then$|if false; then # ringer: no cgiserver|' "$start"
for name in $removed; do
    [ -f "$app/$name" ] || die "the app partition has no $name"
    rm -f "$app/$name"
done

# inittab: init runs start_app (rcS) first, then these, restarting each when
# it exits. The bridge finds the camera's bus and paths itself; dropbear makes
# its host key on para at first use (-R).
inittab="$root/etc/inittab"
grep -q ringer "$inittab" && die "inittab already starts ringer"
{
    echo
    echo "# UniFi Protect bridge"
    echo "::respawn:/usr/bin/ringer"
    echo "::respawn:/usr/libexec/ringer/dropbear -F -R -p 22"
} >> "$inittab"

SECTION="6 7" "$here/../pakfs.sh" repack "$pak" "$work" "$out" > "$work/repack.log" 2>&1 ||
    { tail -20 "$work/repack.log" >&2; die "repacking failed (log: $work/repack.log)"; }

check="$work/check"
SECTION="6 7" "$here/../pakfs.sh" unpack "$out" "$check" > /dev/null
croot=$(echo "$check"/rootfs_tree/*/rootfs)
cmp -s "$bin" "$croot/usr/bin/ringer" || die "ringer differs in $out"
[ -z "$config" ] || cmp -s "$config" "$croot/etc/ringer/ringer.toml" ||
    die "config differs in $out"
[ -z "$cert" ] || cmp -s "$cert" "$croot/etc/ringer/cert.pem" ||
    die "cert differs in $out"
cmp -s "$start" "$croot/etc/init.d/start_app" || die "start_app differs in $out"
cmp -s "$here/ringer-device" "$croot/usr/bin/ringer-device" ||
    die "ringer-device differs in $out"
cmp -s "$inittab" "$croot/etc/inittab" || die "inittab differs in $out"
cmp -s "$pubkey" "$croot/root/.ssh/authorized_keys" || die "authorized_keys differs in $out"
capp=$(echo "$check"/app_tree/*/app)
for name in $removed; do
    [ ! -e "$capp/$name" ] || die "$name still in $out"
done
echo "build.sh: checked $out (read back)"
echo "build.sh: SSH on port 22, root, key $(basename "$pubkey") only"
echo "build.sh: removed $removed"
