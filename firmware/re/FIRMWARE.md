# The Reolink Video Doorbell WiFi firmware

What is known about the stock camera and its firmware that isn't tied to
one piece of the bridge's code. Facts about something the bridge uses live
next to that code: the message bus in `bridge/src/reolink/bus.rs`, the
config store in `store.rs` and `fields.rs`, the stream buffer in
`streambuf.rs`, snapshots in `snap.rs`, the SD card in `sd.rs`, setting Wi-Fi
in `wifi.rs`, updates in `upgrade.rs` and `firmware/pakfs.sh`, the flash
layout in `firmware/qemu/flash.py`.

Sources: static analysis of firmware v3.0.0.7106_2609241882 (hardware
`DB_566128M5MP_W`), the emulated camera, and the bench camera (a Video
Doorbell WiFi, item `D340W`, shipped with v3.0.0.6460_2605211897), which
says where it was the source. The tools are in this directory (AGENTS.md,
"Reverse engineering").

## Hardware

| | |
|---|---|
| SoC | Novatek NA51089 = NT98566 (as in the B800) |
| CPU | one Cortex-A9 core, ARMv7-A, VFPv3-D32 hard-float, NEON |
| OS | Linux 4.19.91, U-Boot 2019.04, Buildroot 2020.02, glibc 2.30 |
| Sensor / Wi-Fi | OmniVision OS05A10 or OS05B10, 5 MP / Realtek 8812 |
| RAM | 128 MB: Linux 75 MB, HDAL (encoder + AI) 53 MB |
| Flash | 128 MB SPI NAND |
| Encoding | ISP, H.264/H.265, JPEG and AI in Novatek hardware (HDAL) |
| AI models | `/mnt/src/CNNLib/para/`: `ppvpd.bin` (person/vehicle/pet, 3.2 MB), `fd.bin` (face), `nvt_ns_model.bin`, `cds.bin`, `qrcode.bin` |

`device`'s main stream is tiled above 2048 pixels wide, and its video
process unit runs 2-plane SHDR. Replacing `device` would mean rebuilding
against Novatek's closed HDAL with per-sensor ISP tuning and no access to
the AI models.

**Board versions.** The device tree's `/bc_info/board_id` (the bench camera's
is 2, though the device tree in its image says 0):

- 0 and 1: `start_app` loads a `th1520` audio input processor on `ttyS2`.
- 0: `device` pulls GPIO 132 low for 3 s after each press; what it drives is
  unknown.
- Others: holding the button for 3 s starts chime pairing instead, and GPIO 132
  stays high.

The button is GPIO 9, active low, polled by `device`. Nothing found drives a
wired chime: `support_wired_chime_detect` isn't set in this model's `dvr.xml`,
and Reolink has the wired chime bypassed. The Reolink Chime's radio is in
`bridge/src/reolink/chime.rs`; `alarmcenter` also updates the firmware of the
CC1311 and of paired chimes from `/mnt/app/sub1g`.

A microSD card inserted after boot needs `modprobe mmc_na51055` before
`/mnt/sda` mounts: `S99` loads the driver only at boot, and only when GPIO
171 is 0.

The PoE doorbell's SoC is unconfirmed. Battery doorbells sleep and expose
nothing on the network, and their firmware isn't public; the D340P is a
different product with no public firmware.

## Getting in

- **Serial + U-Boot:** `getty` on ttyS0 is gated by `serial_check.sh`, but
  U-Boot with `init=/bin/sh` gives root; it needs three pads soldered.
- **Baichuan** (`netserver`, TCP 9000): no arbitrary command execution
  found (`popen` only runs `wpa_cli ... status`).
- **The stock web UI:** a factory-fresh camera (6460) has only Baichuan on
  TCP 9000 open, and `admin` with an empty password. Baichuan's `SetNetPort`
  (cmd 36) opens HTTP/HTTPS/RTSP/RTMP/ONVIF (80/443/554/1935/8000); the web
  UI then takes `admin` with no password, and its firmware upload installs
  an image built by `firmware/image/build.sh`. The update has no signature
  (`firmware/pakfs.sh`).

## Processes

`/etc/init.d/start_app`, run from `S99_Sysctl` (the last `rcS` script),
starts the stock processes from `/mnt/app`:

| Process | Role |
|---|---|
| router | message bus, config store, `/dev/watchdog` |
| device | sensor, ISP, encoder, audio, AI, NTP, Wi-Fi, talk playback |
| alarmcenter | PIR, chime radio, alarms on motion, AI and the button |
| rtsp | live555 RTSP server |
| nginx + cgiserver.cgi | HTTP API and web UI |
| netserver | Baichuan for the Reolink app (TCP 9000, UDP 2000, 2018 and an ephemeral port): preview, playback, settings, talk, firmware upload, Wi-Fi provisioning |
| upgrade | firmware updates, local and online |
| recorder | SD recording, timelapse, event log, card state |
| cloud / push / ftp / onvif / netclient | Reolink cloud, notifications, uploads, ONVIF, Home Hub |
| factory | production provisioning (UDP 2009; UID, keys and body code into `sp`); exits after 10 min |

`firmware/image/build.sh` says which the image removes. `upgrade` runs
`killall -9` on `netserver` and `factory` before flashing.

**The watchdog.** `router` expects a module for each of `alarmcenter`,
`device`, `push`, `recorder`, `upgrade`, `ftytest`, `netserver`,
`netclient`, `ftp`, `cgiserver.cgi`, `play`, `onvif`, `rtsp`, `diagnose`,
`cloud`, `mcu` and `smarthome` whose binary exists in `/mnt/app` (it logs
`expect mod_cnt(N)`). It feeds `/dev/watchdog` (60 s timeout) only while
every expected module has registered; with one missing the feed stops and
the camera resets after 180 s grace + 60 s ≈ 237 s. So removing a process
needs both its `start_app` line and its binary. `MSG_MOD_EXIT_NOTIFY` (1001)
tells every module to exit; `MSG_POWER_RESET` (1002) broadcasts 1001 and
resets the SoC after `payload u32 + 7` s. A killed `router` resets the
camera ~60 s later (the watchdog timeout).

**`device`.** Nothing stock restarts it; `ringer-device` does in the
image. On the bench camera a killed `device` is back after the supervisor's
15 s wait, and the bridge's streams reconnect ~20 s after the kill without
the bridge restarting (its bus registration stays, since `router` does).
`device`'s `sys_monitor` only sends status messages; its network monitor
handles Wi-Fi/DHCP and reboots only on a PoE error, and it starts nginx if
`/mnt/app/nginx` exists.

**`recorder`.** One process, six bus modules (`FUN_00016f78`,
`FUN_0001717c`): 74 `RECM`; 124 `RECD`, recording on motion/AI/ring
(`20001`-`20003`) to `/mnt/sda/Mp4Record/`; 125 `STG_`, the card (mount
`FUN_00022740`, `21101 MSG_STG_INFO_GET`, `21102` format, `21104` reinit,
`21105 MSG_STG_MOUNT_INFO_GET` (8 bytes, `FUN_0002309c`; not in
`bus-names.tsv`), `21103`/`21106` broadcasts, disk-full polling, file search
and delete `21001`-`21013` for the Reolink app's playback); 140 timelapse;
116 `ELOG`, `/mnt/sda/ev_log/*.log`; 154 `FILE_MGR`,
`/mnt/sda/data/system_log_info0`. Idle on the bench camera: 3.4 MB RSS
(1.8 MB PSS), 7 threads, ~1.5% of the core.

`device`'s snapshots depend on it: its snapshot state machine
(`FUN_000582d8`) asks module 125 for `21105` first and, unanswered, fails
with `snap wait_sdc timeout`. With a card the JPEG goes to
`/mnt/sda/.snap_cache/`, else `/mnt/tmp/`. Under qemu an image without
`recorder` (line and binary) boots without a watchdog reset
(`expect mod_cnt(4)`) and events and video work, but snapshots fail and
`MSG_STG_INFO_GET` gets `ret -10009`. Dropping `recorder` would need the
bridge to answer as module 125, which `router` may not allow a second
client.

## Stream buffer keyframe index

The stock writer keeps two indexes in a stream buffer that the bridge doesn't
use (all fields u32 unless noted):

- In the header, a ring of 256 keyframes at `0xb68`: first entry, count, then
  0x20-byte entries `{position, cycle, time(), 0, u64 pts, serial, 0}`. An entry
  goes once the writer overwrites its position.
- After the data ring, a 0xcc-byte record per block: the cycle it was written
  in, first entry, count, then 24 entries `{offset in the block, time()}` of the
  keyframes that start in it.

## Wi-Fi

The config is an 804-byte (`0x324`) `cfg_wifi_t` in `router`'s store, saved
as `/mnt/para/link.cfg` (`link_config_t` XML). The router's validation
(`FUN_000775e4`) takes an SSID shorter than 32 bytes and a key that is empty
or 8 to 63 bytes. Layout (little-endian; from router `FUN_00059c6c` load and
`FUN_0006743c` save, and the captured `SetWifi` payload):

```text
+0x000 u32   wifimode
+0x004 u32   station.freq_policy (1, 3 or 4; cgiserver rejects others)
+0x008 [u8;128] station.ssid   (NUL-padded)
+0x088 [u8;128] station.key    (plain text, NUL-padded; not obfuscated)
+0x108 [u8;32]  country_code
+0x128 u32      station.bdhcp
+0x12c u32      station.bautodns
+0x130 [u8;16]  station.ip
+0x140 [u8;24]  station.mac
+0x158 [u8;16]  station.gateway
+0x168 [u8;16]  station.netmask
+0x178 [u8;16]  station.dns1
+0x188 [u8;16]  station.dns2
+0x19c u32      ap.hide_ssid
+0x1a0 [u8;128] ap.ssid
+0x220 [u8;128] ap.key
+0x2a0 u32      ap.auth_mode
+0x2a4 u32      ap.encrypt_type
+0x2a8 u32      ap.channel
+0x2ac u32      ap.netbase.dhcp
+0x2b0 u32      ap.netbase.auto_dns
+0x2b4 [u8;16]  ap.netbase.ip
+0x2c4 [u8;24]  ap.netbase.mac
+0x2dc [u8;16]  ap.netbase.gateway
+0x2ec [u8;16]  ap.netbase.netmask
+0x2fc [u8;16]  ap.netbase.dns1
+0x30c [u8;16]  ap.netbase.dns2
+0x31c u32      ap.netbase.auto_assign_ip
```

`cgiserver`'s `GetWifi` masks a non-empty key as `***********` in its JSON.

On `device`, the network module's `MSG_CFG_WIFI_NOTIFY` handler
(`FUN_00032fd4`) stores the struct and, when the station SSID/key,
freqPolicy or country change, writes `/mnt/tmp/atheros_config.conf` and
starts `/sbin/wpa_supplicant -i wlan0 -c ... -B` (the config has
`ctrl_interface=/mnt/tmp/wpa_supplicant`, `update_config=1`, `ap_scan=1`,
and a `network` block: `scan_ssid=1`, `ssid="..."`, and for a key shorter
than 64 bytes `psk='<hex of the key bytes>'`, or `key_mgmt=NONE` when the
key is empty). It leaves the separate `eth0` net state alone, so Ethernet
stays up. A wrong key only leaves wlan0 unassociated while wpa_supplicant
retries; the device monitor's reset/reboot path (`FUN_00037d64`) is for a
missing `wlan0` interface, not an authentication failure.

On the bench camera, with Wi-Fi set while on Ethernet, `device` started
`wpa_supplicant` only once the cable was pulled; then, without a reboot,
`LINK` (110) sent 10003 naming `wlan0`, `CONF` sent
`MSG_CFG_LINK_CTRL_NOTIFY` (2149) = 1, and `wlan0` had a DHCP address 7 s
after the link went down. The config `device` wrote had the network twice:
5 GHz only at priority 10, and any band at priority 1. `netserver` sets
Wi-Fi through the same store.
