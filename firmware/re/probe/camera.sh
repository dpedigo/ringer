#!/bin/sh
# camera.sh: facts about a running camera, for probe.py. Runs on the camera
# (piped in over SSH as `sh -s`) with the camera's busybox only. Each section
# starts with a line "=== <name>"; probe.py splits on those. Read-only.

sec() { echo "=== $1"; }

sec version;  cat /mnt/app/version_file 2>&1; echo; cat /mnt/app/version.json 2>&1
sec uname;    uname -a
sec uptime;   cat /proc/uptime; uptime
sec date;     date -u +%Y-%m-%dT%H:%M:%S
sec cpuinfo;  cat /proc/cpuinfo
sec meminfo;  cat /proc/meminfo
sec free;     free
sec df;       df
sec mounts;   cat /proc/mounts
sec mtd;      cat /proc/mtd
sec net;      ls /sys/class/net; ip addr 2>&1
sec listen;   netstat -lntup 2>&1
sec unix;     cat /proc/net/unix
sec sysvipc;  cat /proc/sysvipc/shm 2>&1
sec shm;      ls -la /dev/shm 2>&1
sec tmp;      ls -la /tmp /mnt/tmp 2>&1
sec dev;      ls -la /dev 2>&1
sec sd;       ls -la /mnt/sda 2>&1; grep -E 'mmc|sd[a-z]' /proc/partitions
sec bridge;   ls -la /mnt/tmp/ringer /mnt/para/ringer 2>&1
sec bridge_config
cfg=/etc/ringer/ringer.toml
[ -f /mnt/para/ringer/ringer.toml ] && cfg=/mnt/para/ringer/ringer.toml
echo "config: $cfg"
grep -E '^[[:space:]]*(name|preset|talkback_port|control_port|stationary_secs|opus_complexity|ip|host)[[:space:]]*=' \
    "$cfg" 2>&1
sec dvr;      cat /mnt/app/dvr.xml 2>&1
sec service_cfg
grep -E '<(web|onvif|rtsp) ' /mnt/para/service.cfg 2>&1
sec watchdog
ls -l /dev/watchdog* 2>&1
cat /proc/sys/kernel/watchdog_thresh 2>/dev/null || echo "(no /proc/sys/kernel/watchdog_thresh)"
sec top;      top -bn1 2>&1

# CPU per process: two samples of /proc/stat and every /proc/<pid>/stat,
# 10 s apart; probe.py works out the percentages.
cpu() {
    sec "cpu$1"
    head -1 /proc/stat
    for d in /proc/[0-9]*; do cat "$d/stat" 2>/dev/null; echo; done
}
cpu 0
sleep 10
cpu 1

sec rss;      grep -H VmRSS /proc/[0-9]*/status 2>/dev/null
sec cmdline
for d in /proc/[0-9]*; do
    printf '%s ' "${d#/proc/}"; tr '\0' ' ' < "$d/cmdline" 2>/dev/null; echo
done

# What the stock streaming processes hold open: where the stream buffer
# lives (libstreambuffer).
for p in device rtsp netserver recorder router ringer; do
    for pid in $(pidof "$p"); do
        sec "fd $p $pid";   ls -l "/proc/$pid/fd" 2>&1
        sec "maps $p $pid"; grep -vE '\.so|\[(heap|stack|vdso|vectors|sigpage)\]' "/proc/$pid/maps" 2>&1
    done
done

# Who holds the bus socket or the watchdog (the stock processes connect to
# /dev/ROUT and bind /dev/<MOD>; router opens /dev/watchdog).
sec bus_clients
# shellcheck disable=SC2010 # one ls+grep is much faster than readlink per fd on the A9
ls -l /proc/[0-9]*/fd/* 2>/dev/null |
    grep -E '/proc/[0-9]+/fd/[0-9]+ -> /dev/(ROUT|RPCT|watchdog)' || true

sec dmesg;    dmesg
