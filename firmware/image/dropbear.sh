#!/usr/bin/env bash
# dropbear.sh: build the SSH server build.sh installs: dropbear
# 2026.95, static, for ARMv7 (the musl toolchain in build.sh's container),
# one binary for dropbear, dropbearkey and scp. Output: work/dropbearmulti.
set -euo pipefail
command -v arm-linux-musleabihf-gcc > /dev/null ||
    { echo "dropbear.sh: runs in build.sh's container: build.sh builds it when needed" >&2; exit 1; }
here="$(cd "$(dirname "$0")" && pwd)"
work="$here/../work"
ver=2026.95
sha=931b8ed5e8f5493951af656bf0e52164e7cc49a073f8942fabb580472680ad36
mkdir -p "$work/dropbear"; cd "$work/dropbear"
if [ ! -d dropbear-$ver ]; then
    [ -f dropbear-$ver.tar.bz2 ] ||
        curl -sSfL -o dropbear-$ver.tar.bz2 https://matt.ucc.asn.au/dropbear/releases/dropbear-$ver.tar.bz2
    echo "$sha  dropbear-$ver.tar.bz2" | sha256sum -c --quiet
    tar xf dropbear-$ver.tar.bz2
fi
# Changes from dropbear's defaults (src/default_options.h): key-only login,
# no forwarding (a maintenance shell, not a way into the LAN), a PATH that
# finds the image's and the stock tools, and host keys on para (made on first
# use with -R; the rootfs is read-only), so they survive updates.
cat > dropbear-$ver/localoptions.h <<'H'
#define DROPBEAR_SVR_PASSWORD_AUTH 0
#define DROPBEAR_SVR_AGENTFWD 0
#define DROPBEAR_SVR_LOCALTCPFWD 0
#define DROPBEAR_SVR_REMOTETCPFWD 0
#define DROPBEAR_SVR_LOCALSTREAMFWD 0
#define DROPBEAR_SVR_REMOTESTREAMFWD 0
#define DEFAULT_PATH "/usr/libexec/ringer:/mnt/app:/usr/sbin:/usr/bin:/sbin:/bin"
#define ED25519_PRIV_FILENAME "/mnt/para/ringer/ssh_host_ed25519_key"
#define ECDSA_PRIV_FILENAME "/mnt/para/ringer/ssh_host_ecdsa_key"
#define RSA_PRIV_FILENAME "/mnt/para/ringer/ssh_host_rsa_key"
H
# Chained with &&: set -e doesn't apply left of ||.
(
    cd "dropbear-$ver" &&
    ./configure -q --host=arm-linux-musleabihf --enable-static --disable-zlib \
        --disable-syslog --disable-lastlog --disable-utmp --disable-utmpx \
        --disable-wtmp --disable-wtmpx --disable-loginfunc > /dev/null &&
    make -s -j8 PROGRAMS="dropbear dropbearkey scp" MULTI=1 STATIC=1 &&
    arm-linux-musleabihf-strip dropbearmulti
) > "$work/dropbear/build.log" 2>&1 ||
    { tail -20 "$work/dropbear/build.log" >&2; exit 1; }
cp dropbear-$ver/dropbearmulti "$work/dropbearmulti"
echo "dropbear.sh: built $work/dropbearmulti"
