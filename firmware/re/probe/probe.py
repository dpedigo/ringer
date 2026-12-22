#!/usr/bin/env python3
"""probe.py: answer the "needs a camera" questions (the code's `Open:` notes) from a
camera running the ringer image, in one run.

    probe.py [options] root@<camera>

Writes a directory (default firmware/work/probe-<camera>-<UTC time>) with the
raw data and summary.md, which goes through the open questions one by one.
Every step is independent: one that fails is noted in the summary and the rest
still run.

  facts     camera.sh over SSH: versions, memory, CPU and RSS per process,
            the process list, flash layout, sockets and /dev bus modules,
            SysV shared memory (/proc/sysvipc/shm), dvr.xml,
            watchdog config and holders, the stream processes' open files and
            mappings, dmesg.
  log       The bridge's log (/mnt/tmp/ringer): bus registration and
            slot 144, every bus message it received, MSG_SNAP_SNAPPIC timings
            and sizes, warnings and errors.
  streams   The shared-memory stream buffers, read through /proc/<pid>/mem:
            header mode per stream, frame types/sizes, the main stream's
            extended header bytes, and audio format index/ADTS header.
  guided    (--guided; asks you to do things) doorbell press, someone walking
            past (8011 raw 1320 bytes, AI boxes, main-stream extended header),
            a real day/night sensor switch by covering the lens, and a 1 kHz
            test tone played through the bridge's talk path to the speaker.
  backup    (--backup) every flash partition with nanddump, checked by md5.

Read-only unless --guided, which asks before playing a tone and asks you to
press/cover things.
"""

import argparse
import concurrent.futures
import hashlib
import json
import re
import socket
import subprocess
import sys
import time
from collections import Counter, defaultdict
from datetime import UTC, datetime
from pathlib import Path

import parsers as P

HERE = Path(__file__).resolve().parent
LOGDIR = "/mnt/tmp/ringer"

# Bus messages the bridge cares about (bridge/src/reolink/bus.rs).
BUS_NAMES = {
    8005: "motion (MSG_ENC_MD_STAT_MODIFY)",
    8011: "AI (MSG_ENC_AI_STAT_MODIFY)",
    14016: "doorbell (MSG_SYS_DOORBELL_BTN_NOTIFY)",
    9103: "day/night (MSG_IPS_CBW_MODIFY)",
    6002: "talk open",
    6003: "talk close",
    6004: "talk feed",
}
AI_TYPES = ["people", "vehicle", "dog_cat", "face", "package"]


class Probe:
    def __init__(self, a):
        self.a = a
        self.host = a.target.split("@")[-1]
        stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ")
        self.out = Path(
            a.out or HERE.parents[1] / "work" / f"probe-{self.host}-{stamp}"
        )
        self.out.mkdir(parents=True, exist_ok=True)
        self.summary = []  # (section, lines)
        self.facts = {}
        self.cmdlines = {}

    def ssh_cmd(self):
        c = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]
        if self.a.port:
            c += ["-p", str(self.a.port)]
        for o in self.a.ssh_opt:
            c += ["-o", o]
        if self.a.identity:
            c += ["-i", self.a.identity]
        return c + [self.a.target]

    def ssh(self, cmd, stdin=None, binary=False, timeout=120):
        r = subprocess.run(
            self.ssh_cmd() + [cmd],
            input=stdin,
            capture_output=True,
            timeout=timeout,
            check=False,
        )
        if r.returncode == 255:
            raise RuntimeError("ssh: " + r.stderr.decode(errors="replace").strip())
        return r.stdout if binary else r.stdout.decode(errors="replace")

    def save(self, name, data):
        p = self.out / name
        p.parent.mkdir(parents=True, exist_ok=True)
        if isinstance(data, (dict, list)):
            data = json.dumps(data, indent=2)
        p.write_bytes(data if isinstance(data, bytes) else data.encode())
        return p

    def section(self, title, lines):
        self.summary.append((title, lines))
        print(f"\n## {title}")
        for l in lines:
            print(l)

    def cam_now(self):
        return self.ssh("date -u +%Y-%m-%dT%H:%M:%S").strip()

    def ask(self, prompt):
        if not sys.stdin.isatty():
            return ""
        return input(f"\n>>> {prompt} ")

    def shm_rows(self):
        return P.parse_sysvipc_shm(self.facts.get("sysvipc", ""))

    def dvr(self):
        return P.parse_dvr_attrs(self.facts.get("dvr", ""))

    def parse_cmdlines(self):
        out = {}
        for line in self.facts.get("cmdline", "").splitlines():
            m = re.match(r"^(\d+)\s*(.*)$", line)
            if m:
                out[int(m.group(1))] = m.group(2).strip()
        return out

    def step_facts(self):
        raw = self.ssh("sh -s", stdin=(HERE / "camera.sh").read_bytes(), timeout=360)
        self.save("facts.txt", raw)
        secs, name = {}, None
        for line in raw.splitlines():
            if line.startswith("=== "):
                name = line[4:]
                secs[name] = []
            elif name is not None:
                secs[name].append(line)
        self.facts = {k: "\n".join(v) for k, v in secs.items()}
        self.cmdlines = self.parse_cmdlines()
        f = self.facts
        lines = [
            f"- Firmware: `{f.get('version', '?').splitlines()[0] if f.get('version') else '?'}`",
            f"- Kernel: `{f.get('uname', '?').strip()}`",
            (
                f"- Uptime: {f.get('uptime', '?').splitlines()[0].split()[0] if f.get('uptime') else '?'} s"
                " (run again after an hour: a reset uptime means a watchdog reboot)"
            ),
        ]
        mem = dict(re.findall(r"^(\w+):\s+(\d+)", f.get("meminfo", ""), re.MULTILINE))
        if mem:
            lines.append(
                f"- Memory: {int(mem.get('MemTotal', 0)) // 1024} MB total, "
                f"{int(mem.get('MemAvailable', mem.get('MemFree', 0))) // 1024} MB available"
            )
        nets = f.get("net", "").split("\n", 1)[0].split()
        lines.append(
            f"- Interfaces: {' '.join(nets) or '?'} (the bridge takes its MAC from wlan0, else eth0)"
        )
        lines.append("- Flash partitions (/proc/mtd):")
        lines += ["  " + l for l in f.get("mtd", "").splitlines()]
        lines += self.cpu_rss_table()
        procs = [
            f"  - {pid} {self.cmdlines.get(pid, '')}"
            for pid in sorted(self.cmdlines)
            if self.cmdlines.get(pid) and not self.cmdlines[pid].startswith("[")
        ]
        lines.append(f"- Processes ({len(procs)}):")
        lines += procs
        bridge = f.get("bridge", "")
        lines.append(
            f"- Adoption state file: {'present' if 'state.json' in bridge else 'missing'}"
        )
        cfg = f.get("bridge_config", "").strip()
        if cfg:
            lines.append("- Bridge config (non-secret keys):")
            lines += ["  " + l for l in cfg.splitlines()]
        dvr = self.dvr()
        if dvr:
            ai = dvr.get("ai_type", "?")
            ai_types = ", ".join(dvr.get("ai_types", [])) or "none"
            lines.append(
                f"- dvr.xml: model `{dvr.get('display_type_info', '?')}`, "
                f"ai_type `{ai}` -> {ai_types}; talk "
                f"rate {dvr.get('talk_sample_rate', '?')} Hz, "
                f"{dvr.get('talk_samples_perframe', '?')} samples/frame, "
                f"default_audio_type {dvr.get('default_audio_type', '?')}, "
                f"support_aac_audio {dvr.get('support_aac_audio', '?')}"
            )
        svc = [l.strip() for l in f.get("service_cfg", "").splitlines() if l.strip()]
        if svc:
            lines.append("- Factory para/service.cfg services:")
            lines += [f"  - `{l}`" for l in svc]
        rows = self.shm_rows()
        lines.append(f"- SysV shared memory ({len(rows)} segments):")
        for r in rows:
            label = P.shm_label(r["key"])
            extra = ""
            if r.get("cpid") is not None:
                extra = f", cpid {r['cpid']}, lpid {r['lpid']}"
            lines.append(
                f"  - key `0x{r['key']:08x}` shmid {r['shmid']}, "
                f"{r['size']} B, nattch {r['nattch']}{extra}"
                + (f" ({label})" if label else "")
            )
        sockets = [
            line.split()[-1]
            for line in f.get("dev", "").splitlines()
            if line.startswith("srwx") and line.split()
        ]
        lines.append(f"- /dev bus sockets: {', '.join(sockets) or 'none'}")
        clients = [
            l.strip() for l in f.get("bus_clients", "").splitlines() if l.strip()
        ]
        lines.append("- Holders of /dev/ROUT, /dev/RPCT or /dev/watchdog:")
        lines += [f"  - `{c}`" for c in clients] or ["  - none"]
        wd = [
            l
            for l in f.get("dmesg", "").splitlines()
            if re.search(r"watchdog|wdt", l, re.IGNORECASE)
        ]
        lines.append(f"- dmesg watchdog lines: {len(wd)}")
        lines += ["  `" + l.strip() + "`" for l in wd[:5]]
        wcfg = [l.strip() for l in f.get("watchdog", "").splitlines() if l.strip()]
        lines.append("- Watchdog config:")
        lines += [f"  - `{l}`" for l in wcfg] or ["  - none"]
        streams = sorted(
            {
                l
                for k, v in f.items()
                if k.startswith(("fd ", "maps "))
                for l in v.splitlines()
                if re.search(
                    r"shm|sb_|stream|/dev/(?!null|pts|console|tty|urandom|random)", l
                )
            }
        )
        lines.append(
            f"- Stream buffer candidates (open files and mappings of the stock"
            f" stream processes; all in facts.txt): {len(streams)}"
        )
        lines += ["  `" + l.strip()[-120:] + "`" for l in streams[:15]]
        self.section("Camera facts", lines)

    def cpu_rss_table(self):
        f = self.facts

        def sample(txt):
            lines = txt.splitlines()
            if not lines:
                return 0, {}
            total = sum(int(x) for x in lines[0].split()[1:])
            procs = {}
            for l in lines[1:]:
                if ")" not in l:
                    continue
                head, rest = l.rsplit(")", 1)
                pid, comm = head.split(" (", 1)
                fl = rest.split()
                procs[int(pid)] = (comm, int(fl[11]) + int(fl[12]))  # utime + stime
            return total, procs

        t0, p0 = sample(f.get("cpu0", ""))
        t1, p1 = sample(f.get("cpu1", ""))
        rss = {
            int(m[0]): int(m[1])
            for m in re.findall(r"/proc/(\d+)/status:VmRSS:\s+(\d+)", f.get("rss", ""))
        }
        rows = []
        for pid, (comm, j1) in p1.items():
            j0 = p0.get(pid, (comm, j1))[1]
            cpu = 100.0 * (j1 - j0) / (t1 - t0) if t1 > t0 else 0.0
            if rss.get(pid, 0) or cpu > 0.05:
                rows.append((comm, pid, rss.get(pid, 0), cpu))
        rows.sort(key=lambda r: -r[2])
        self.save(
            "processes.json",
            [
                {
                    "comm": c,
                    "pid": p,
                    "rss_kb": r,
                    "cpu_pct": round(u, 2),
                    "cmdline": self.cmdlines.get(p, ""),
                }
                for c, p, r, u in rows
            ],
        )
        out = [
            "- Processes by RSS (CPU over 10 s):",
            "",
            "  | Process | PID | RSS MB | CPU % |",
            "  |---|---|---|---|",
        ]
        out += [
            f"  | {c} | {p} | {r / 1024:.1f} | {u:.1f} |" for c, p, r, u in rows[:25]
        ]
        out += ["", f"  Total RSS: {sum(r[2] for r in rows) / 1024:.1f} MB"]
        return out

    def bridge_log(self, since=None, until=None):
        txt = self.ssh(
            f"cat {LOGDIR}/previous {LOGDIR}/current 2>/dev/null", timeout=60
        )
        lines = txt.splitlines()
        if since or until:
            # Lines start with the bridge's UTC timestamp, the same clock as `date`.
            lines = [
                l
                for l in lines
                if l[:19] >= (since or "") and (not until or l[:19] <= until)
            ]
        return lines

    @staticmethod
    def bus_frames(lines):
        """Parse the bridge's `bus <-` / `bus ->` debug lines into dicts."""
        out = []
        for l in lines:
            if "bus <- snapshot" in l:
                continue
            m = re.search(r"bus (<-|->)", l)
            if not m:
                continue
            kv = dict(re.findall(r"(\w+)=(\S+)", l[m.end() :]))
            kv["dir"] = m.group(1)
            kv["time"] = l[:26]
            out.append(kv)
        return out

    @staticmethod
    def ai_lines(hexdata, stamp=""):
        """Decode one logged 8011 payload as bus.rs parse_ai_boxes reads it."""
        raw = unhex(hexdata)
        if not raw:
            return [f"- {stamp}8011 payload was not valid hex (len {len(hexdata)})"]
        orig = len(raw)
        info = P.parse_ai_8011(raw[:1320])
        bits = ", ".join(info["bits"]) or "none"
        lines = [
            (
                f"- {stamp}8011 raw {orig} B logged (trailing zeros trimmed; padded to 1320): "
                f"channel {info['channel']}, state 0x{info['state']:08x} ({bits})"
            )
        ]
        for buf in info["buffers"]:
            active = [r for r in buf["records"] if r["state"]]
            if not (buf["count"] or active or buf["width"] or buf["height"]):
                continue
            lines.append(
                f"  - {buf['type']}: source {buf['width']}x{buf['height']}, "
                f"count {buf['count']}, active {len(active)}"
            )
            for r in active[:4]:
                lines.append(
                    f"    - box ({r['x1']},{r['y1']})-({r['x2']},{r['y2']}) "
                    f"score {r['score']} class {r['class']} state {r['state']} "
                    f"norm {r.get('norm', {})}"
                )
        return lines

    def bus_lines(self, frames, msgs):
        out = []
        for msg in msgs:
            seen = [f for f in frames if f.get("msg") == str(msg) and f["dir"] == "<-"]
            datas = {}
            for f in seen:
                datas.setdefault(f.get("data", ""), []).append(f.get("from", "?"))
            out.append(f"- {msg} {BUS_NAMES.get(msg, '')}: {len(seen)} received")
            for d, frm in list(datas.items())[:12]:
                out.append(
                    f"  - words {words(d)} x{len(frm)} from module {frm[0]}"
                    f" (hex `{d[:48]}`)"
                )
        return out

    def step_log(self):
        lines = self.bridge_log()
        self.save("bridge.log", "\n".join(lines) + "\n")
        frames = self.bus_frames(lines)
        reg = [l for l in lines if "bus: registered" in l]
        refused = [l for l in lines if "router refused registration" in l]
        hb = [l for l in lines if "bus: first heartbeat" in l]
        out = [
            (
                f"- Log lines: {len(lines)}, from `{lines[0][:19] if lines else '-'}`"
                f" to `{lines[-1][:19] if lines else '-'}`"
            ),
            (
                f"- Bus module 144 (slot 144): registered {len(reg)} times, "
                f"refused {len(refused)}"
                + (f", last `{log_msg(reg[-1])}`" if reg else "")
            ),
        ]
        if refused:
            out += [f"  - refused: `{log_msg(l)}`" for l in refused[:3]]
        if hb:
            out.append(
                f"  - first heartbeat before registration: `{log_msg(hb[-1], 120)}`"
            )
        bus_debug = bool(frames)
        if not bus_debug:
            out.append(
                "- No `bus <-` debug frames in the log (RUST_LOG hides bus debug): "
                "8011/9103 raw payloads need ringer::reolink::bus=debug"
            )
        out += self.bus_lines(frames, [8005, 8011, 14016, 9103])
        ai_seen = ai_frames(frames)
        if ai_seen:
            out.append("- 8011 payloads (decoded with bus.rs offsets):")
            for f in ai_seen[:6]:
                out += self.ai_lines(f.get("data", ""), stamp=f"{f.get('time', '')} ")
        other = sorted(
            {f.get("msg") for f in frames if f["dir"] == "<-"}
            - {"8005", "8011", "14016", "9103"},
            key=lambda x: int(x) if x and x.isdigit() else 0,
        )
        out.append(
            f"- Other messages received: {', '.join(o for o in other if o) or 'none'}"
        )
        highlights = [
            l
            for l in lines
            if any(
                k in l
                for k in (
                    "moved the camera's HTTPS",
                    "adoption endpoint",
                    "adopted",
                    "stream buffer media connected",
                )
            )
            and " DEBUG " not in l[:40]
        ]
        if highlights:
            out.append("- Info highlights:")
            out += [f"  - `{log_msg(l)}`" for l in highlights[-10:]]
        snaps = P.parse_snapshot_logs(lines)
        if snaps:
            sizes = [s["len"] for s in snaps]
            reply = [s["reply_ms"] for s in snaps]
            total = [s["total_ms"] for s in snaps]
            match = sum(s["len"] == s["declared"] for s in snaps)
            out.append(
                f"- MSG_SNAP_SNAPPIC (bridge log): {len(snaps)} snapshots, "
                f"size {min(sizes)}-{max(sizes)} B (last {sizes[-1]}), "
                f"declared matches {match}/{len(snaps)}, "
                f"reply_ms {min(reply)}-{max(reply)} (avg {sum(reply) / len(reply):.0f}), "
                f"total_ms {min(total)}-{max(total)} (avg {sum(total) / len(total):.0f})"
            )
        else:
            out.append(
                "- MSG_SNAP_SNAPPIC: no `bus <- snapshot` debug lines in the log "
                "(snapshots are taken when Protect asks)"
            )
        for lvl in ("WARN", "ERROR"):
            msgs = Counter(
                re.sub(r"\d+", "N", log_msg(l, None).split(" ", 1)[-1])[:140]
                for l in lines
                if f" {lvl} " in l[:40]
            )
            out.append(f"- {lvl}: {sum(msgs.values())} lines, {len(msgs)} kinds")
            out += [f"  - x{n} `{k}`" for k, n in msgs.most_common(12)]
        self.section("The bridge's log", out)

    def read_mem(self, pid, addr, length, map_end):
        """Read `length` bytes at `addr` from /proc/<pid>/mem (read-only)."""
        if length <= 0:
            return b""
        length = min(length, map_end - addr)
        if length <= 0:
            return b""
        block = 65536
        blocks = (length + block - 1) // block
        if addr + blocks * block <= map_end:
            cmd = (
                f"dd if=/proc/{pid}/mem iflag=skip_bytes skip={addr} "
                f"bs={block} count={blocks} status=none 2>/dev/null"
            )
            data = self.ssh(cmd, binary=True, timeout=180)
            if len(data) >= length:
                return data[:length]
        page = (addr // 4096) * 4096
        skip = addr - page
        pages = (skip + length + 4095) // 4096
        cmd = (
            f"dd if=/proc/{pid}/mem iflag=skip_bytes skip={page} "
            f"bs=4096 count={pages} status=none 2>/dev/null"
        )
        data = self.ssh(cmd, binary=True, timeout=180)
        if len(data) < skip + length:
            raise RuntimeError(
                f"short /proc/{pid}/mem read at {addr:#x}: "
                f"{len(data)} < {skip + length}"
            )
        return data[skip : skip + length]

    def shm_mappings(self, key, min_len):
        order = {"device": 0, "rtsp": 1, "router": 2, "ringer": 3}
        cands = [
            m
            for m in P.parse_maps_sections(self.facts)
            if m.get("shm_key") == key
            and m.get("pid")
            and m["end"] - m["start"] >= min_len
        ]
        cands.sort(key=lambda m: (order.get(m["proc"], 9), -(m["end"] - m["start"])))
        return cands

    def read_window_from(self, m, start, length, data_size):
        if length <= 0:
            return b""
        first = min(length, data_size - start)
        out = self.read_mem(m["pid"], m["start"] + start, first, m["end"])
        rest = length - first
        if rest > 0:
            out += self.read_mem(m["pid"], m["start"], rest, m["end"])
        return out

    def capture_stream(self, stream, max_bytes):
        rows = self.shm_rows()
        bykey = {r["key"]: r for r in rows}
        hkey, dkey = 0x10 + stream, 0x200 + stream
        if hkey not in bykey:
            raise RuntimeError(f"no shared-memory header key 0x{hkey:x}")
        h_maps = self.shm_mappings(hkey, P.HEADER_SIZE)
        if not h_maps:
            raise RuntimeError(f"no mapped header segment for key 0x{hkey:x}")
        hb = None
        last = None
        for m in h_maps:
            try:
                hb = self.read_mem(m["pid"], m["start"], P.HEADER_SIZE, m["end"])
                hdr = P.parse_stream_header(hb)
                break
            except Exception as e:  # noqa: BLE001 - try the next mapping
                last = e
        if hb is None:
            raise RuntimeError(f"reading header key 0x{hkey:x}: {last}")
        kfs = P.parse_keyframes(hb)
        win = P.visible_window(hdr, kfs, max_bytes)
        res = {
            "stream": stream,
            "header_seg": bykey.get(hkey),
            "data_seg": bykey.get(dkey),
            "header": hdr,
            "window": win,
            "keyframes": kfs,
            "header_bytes": hb,
            "data": b"",
            "frames": [],
            "parse_error": None,
            "skipped": 0,
        }
        if win["length"] <= 0:
            return res
        if dkey not in bykey:
            res["parse_error"] = f"no data segment key 0x{dkey:x}"
            return res
        data_len = hdr["data_size"] + hdr["block_count"] * 0xCC
        d_maps = self.shm_mappings(dkey, data_len)
        if not d_maps:
            d_maps = self.shm_mappings(dkey, hdr["data_size"])
        if not d_maps:
            res["parse_error"] = (
                f"no mapped data segment key 0x{dkey:x} (needs {data_len} B)"
            )
            return res
        data = None
        last = None
        for m in d_maps:
            try:
                data = self.read_window_from(
                    m, win["start"], win["length"], hdr["data_size"]
                )
                break
            except Exception as e:  # noqa: BLE001 - try the next mapping
                last = e
        if data is None:
            res["parse_error"] = f"reading data key 0x{dkey:x}: {last}"
            return res
        res["data"] = data
        if win["aligned"]:
            frames, _, err = P.parse_frames(data)
            skipped = 0
        else:
            frames, _, skipped, err = P.scan_frames(data)
        res["frames"] = frames
        res["parse_error"] = err
        res["skipped"] = skipped
        return res

    def stream_summary_lines(self, res, indent=""):
        h = res["header"]
        w = res["window"]
        seg = res.get("header_seg") or {}
        dseg = res.get("data_seg") or {}
        out = [
            (
                f"{indent}- Stream {res['stream']}: header key `0x{0x10 + res['stream']:08x}` "
                f"({seg.get('size', '?')} B), data key `0x{0x200 + res['stream']:08x}` "
                f"({dseg.get('size', '?')} B); mode {h['mode']}, encoder {h['encoder']}, "
                f"block {h['block_size']} x {h['block_count']}, readers {h['readers']}, "
                f"keyframes {h['kframe_count']}, info buffer {h['info_len']} B, "
                f"write pos {h['write_pos']} cycle {h['write_cycle']}"
            )
        ]
        if res.get("parse_error"):
            out.append(f"{indent}  - note: {res['parse_error']}")
        frames = res["frames"]
        if not frames:
            out.append(
                f"{indent}  - no frames in {len(res.get('data', b''))} B window "
                f"(start {w['start']}, length {w['length']}, aligned {w['aligned']})"
            )
            return out
        vg = defaultdict(list)
        ag = defaultdict(list)
        extras = {}
        for f in frames:
            if f["kind"] == "video":
                k = (
                    f["fourcc"],
                    "keyframe" if f["keyframe"] else "non-key",
                    f["extra_len"],
                )
                vg[k].append(f["payload_len"])
                extras.setdefault((f["keyframe"], f["extra_len"]), f["extra_hex"])
            else:
                k = (
                    f["format_index"],
                    f["format_char"],
                    f["codec_char"],
                    f["payload_len"],
                )
                ag[k].append(f)
        out.append(
            f"{indent}  - {len(frames)} frames in {len(res['data'])} B window "
            f"from {'keyframe' if w['aligned'] else 'scan'} at {w['start']} "
            f"(available {w['available']} B)"
        )
        for (fourcc, kind, elen), sizes in sorted(vg.items()):
            out.append(
                f"{indent}  - video {fourcc} {kind} x{len(sizes)}, extra {elen} B, "
                f"payload {min(sizes)}-{max(sizes)} B (avg {sum(sizes) // len(sizes)})"
            )
        for (idx, fmt, codec, plen), fs in sorted(ag.items()):
            sample = fs[0]
            adts = sample.get("adts")
            if adts:
                a = (
                    f"ADTS {adts['header_hex']}: object {adts['object_type']} "
                    f"({adts['rate']} Hz, {adts['channels']} ch), "
                    f"frame_len {adts['frame_len']}, {adts['samples']} samples"
                )
            else:
                a = f"first bytes `{sample['payload_preview']}` (not ADTS)"
            out.append(
                f"{indent}  - audio format index {idx} (char '{fmt}', codec '{codec}') "
                f"x{len(fs)}, payload {plen} B, {a}"
            )
        for (key, elen), extra in sorted(extras.items()):
            label = "keyframe" if key else "non-key"
            raw = bytes.fromhex(extra)
            lz = raw.find(b"lz4 ")
            mark = f", lz4 marker at +{lz}" if lz >= 0 else ""
            if res["stream"] == 0:
                shown = extra
            else:
                shown = extra[:32] + ("..." if len(extra) > 32 else "")
            out.append(f"{indent}  - {label} extra header {elen} B{mark}: `{shown}`")
        if res.get("skipped"):
            out.append(f"{indent}  - skipped {res['skipped']} B before first frame")
        return out

    def step_streams(self):
        out = []
        rows = self.shm_rows()
        if not rows:
            out.append(
                "- no SysV shared memory segments in facts (/proc/sysvipc/shm missing)"
            )
            self.section("Stream buffers", out)
            return
        keys = {r["key"] for r in rows}
        streams = sorted(
            k - 0x10 for k in keys if 0x10 <= k <= 0x1F and (0x200 + (k - 0x10)) in keys
        )
        if not streams:
            out.append("- no stream-buffer header/data key pairs in shared memory")
        for s in streams:
            try:
                res = self.capture_stream(s, self.a.stream_bytes)
            except Exception as e:  # noqa: BLE001 - keep going, note it
                out.append(f"- Stream {s}: failed: {e}")
                continue
            self.save(f"streambuf/stream{s}.header.bin", res["header_bytes"])
            if res["data"]:
                self.save(f"streambuf/stream{s}.bin", res["data"])
            self.save(f"streambuf/stream{s}.json", stream_meta(res))
            out += self.stream_summary_lines(res)
        self.section("Stream buffers", out)

    def window(self, prompt):
        """Mark the camera's time, let the person act, return the log since."""
        since = self.cam_now()
        ans = self.ask(prompt)
        time.sleep(1)
        return ans, self.bridge_log(since=since)

    def step_guided(self):
        out = []
        _, lines = self.window("Press the doorbell button once, then Enter.")
        self.save("guided/doorbell.log", "\n".join(lines))
        out.append("### Doorbell press")
        out += self.bus_lines(self.bus_frames(lines), [14016])
        out += [f"- `{log_msg(l, None)}`" for l in lines if "RING" in l][:3]

        since = self.cam_now()
        with concurrent.futures.ThreadPoolExecutor(max_workers=1) as ex:

            def delayed_capture():
                time.sleep(5)
                try:
                    return self.capture_stream(0, max(self.a.stream_bytes, 256 * 1024))
                except Exception as e:  # noqa: BLE001
                    return {"error": str(e)}

            fut = ex.submit(delayed_capture)
            self.ask(
                "Walk in front of the camera and stay in view for about 12 s "
                "(the main stream is sampled after 5 s), then Enter."
            )
            try:
                sres = fut.result(timeout=180)
            except Exception as e:  # noqa: BLE001
                sres = {"error": str(e)}
        lines = self.bridge_log(since=since)
        self.save("guided/walk.log", "\n".join(lines))
        out.append("### Person in view: 8011 and main-stream extended header")
        frames = self.bus_frames(lines)
        out += self.bus_lines(frames, [8005, 8011])
        ai_seen = ai_frames(frames)
        if ai_seen:
            ai_text = []
            for i, f in enumerate(ai_seen[:12]):
                hexdata = f.get("data", "")
                raw = unhex(hexdata)
                if raw:
                    padded = (raw + b"\0" * 1320)[:1320]
                    self.save(f"guided/8011-{i}.bin", padded)
                ai_text += self.ai_lines(hexdata, stamp=f"{f.get('time', '')} ")
            self.save("guided/8011.log", "\n".join(ai_text) + "\n")
            out += ai_text
        else:
            out.append(
                "- No 8011 received (no person detected, or bus debug logging off)"
            )
        out += [f"- `{log_msg(l)}`" for l in lines if "-> EVENT" in l][:10]
        aligned = self.ask(
            "In the Reolink app, did the detection box line up with the person "
            "and with the main stream (same aspect)? [y/n/blank]"
        )
        out.append(
            f"- Box lined up with the Reolink app overlay: {aligned or 'not asked'}"
        )
        if sres.get("error"):
            out.append(f"- Main stream capture failed: {sres['error']}")
        else:
            self.save("guided/streambuf-main.json", stream_meta(sres))
            self.save("guided/streambuf-main.bin", sres["data"])
            out.append("- Main stream while the person was in view:")
            out += self.stream_summary_lines(sres, indent="  ")

        self.daynight_switch(out)

        self.talk_test(out)
        self.section("Guided", out)

    def daynight_switch(self, out):
        since = self.cam_now()
        self.ask(
            "Cover the camera lens with your hand until the picture turns black & "
            "white (IR LEDs may come on), wait about 10 s, then uncover and wait "
            "about 10 s for colour. Then press Enter."
        )
        lines = self.bridge_log(since=since)
        self.save("guided/daynight.log", "\n".join(lines))
        out.append("### Day/night on the real sensor (cover the lens)")
        frames = self.bus_frames(lines)
        out += self.bus_lines(frames, [9103])
        for f in frames:
            if f.get("msg") == "9103" and f["dir"] == "<-":
                w = words(f.get("data", ""), 2)
                if len(w) >= 2:
                    mode = {1: "night/B&W", 0: "day/colour", 2: "day/colour"}.get(
                        w[0], "unknown"
                    )
                    out.append(
                        f"  - 9103 mode {w[0]} ({mode}), stat {w[1]} at {f.get('time', '')}"
                    )
        scenes = [l for l in lines if "EVENT scene" in l]
        out += [f"- `{log_msg(l)}`" for l in scenes[:10]]
        if not any(f.get("msg") == "9103" for f in frames):
            out.append("- no 9103 debug frames in the log (bus debug off?)")
        visible = self.ask(
            "Did the camera switch to black & white and back to colour? [y/n/blank]"
        )
        out.append(f"- Visibly switched: {visible or 'not asked'}")

    def talk_port(self, lines):
        port = None
        listening = False
        for l in lines:
            if "TALKBACK: listening on udp" in l:
                m = re.search(r"port=(\d+)", l)
                if m:
                    port = int(m.group(1))
                    listening = True
        if port is None:
            cfg = self.facts.get("bridge_config", "")
            m = re.search(r"^\s*talkback_port\s*=\s*(\d+)", cfg, re.MULTILINE)
            port = int(m.group(1)) if m else 7004
        return port, listening

    def make_tone(self):
        try:
            r = subprocess.run(
                [
                    "ffmpeg",
                    "-v",
                    "error",
                    "-f",
                    "lavfi",
                    "-i",
                    "sine=frequency=1000:duration=2",
                    "-c:a",
                    "aac",
                    "-ar",
                    "22050",
                    "-ac",
                    "1",
                    "-f",
                    "adts",
                    "-",
                ],
                capture_output=True,
                timeout=30,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            return b""
        return r.stdout if r.returncode == 0 and r.stdout else b""

    def talk_test(self, out):
        port, listening = self.talk_port(self.bridge_log())
        out.append("### Talk to the speaker")
        if not listening:
            out.append(
                f"- Bridge log has no `TALKBACK: listening on udp`; trying UDP "
                f"port {port} anyway (the bridge starts its listener when Protect "
                "sends ChangeTalkbackSettings on connect)"
            )
        tone = self.make_tone()
        if not tone:
            out.append("- ffmpeg not available or failed to make the 1 kHz AAC tone")
            return
        frames = P.split_adts(tone)
        if not frames:
            out.append("- generated tone had no ADTS frames")
            return
        secs = len(frames) * 1024 / 22050
        ans = self.ask(
            f"Ready to play a {secs:.1f} s, 1 kHz tone on the doorbell speaker "
            f"through the bridge's talk path (UDP {self.host}:{port})? "
            "Enter to play, 's' to skip."
        )
        if ans.strip().lower().startswith("s"):
            out.append("- Test tone skipped by user")
            return
        since = self.cam_now()
        sent = 0
        err = None
        try:
            addr = socket.getaddrinfo(
                self.host, port, socket.AF_INET, socket.SOCK_DGRAM
            )[0][4]
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            for fr in frames:
                sock.sendto(fr, addr)
                sent += len(fr)
                time.sleep(1024 / 22050)
            sock.close()
        except OSError as e:
            err = str(e)
        time.sleep(2)
        lines = self.bridge_log(since=since)
        self.save("guided/talk.log", "\n".join(lines))
        out.append(
            f"- Test tone: {len(frames)} ADTS frames ({sent} B) to {self.host}:{port}"
            + (f", send failed: {err}" if err else "")
        )
        heard = self.ask("Did the doorbell speaker play the 1 kHz tone? [y/n/blank]")
        out.append(f"- Speaker played the tone: {heard or 'not asked'}")
        frames_log = self.bus_frames(lines)
        acks = {}
        for f in frames_log:
            if (
                f["dir"] == "<-"
                and f.get("ack") == "true"
                and f.get("msg") in ("6002", "6003", "6004")
            ):
                k = f"{f['msg']} ret {f.get('ret')}"
                acks[k] = acks.get(k, 0) + 1
        out.append(
            "- Acks: " + (", ".join(f"{k} x{n}" for k, n in acks.items()) or "none")
        )
        talk_lines = [
            f"- `{log_msg(l, 200)}`"
            for l in lines
            if "TALKBACK" in l and " DEBUG " not in l[:40]
        ]
        out += talk_lines[:12]
        if not listening and not talk_lines:
            out.append(
                "- No TALKBACK log lines: the bridge is not listening (adopt/connect "
                "it in Protect first), or UDP didn't reach it."
            )

    def step_backup(self):
        mtd = self.facts.get("mtd") or self.ssh("cat /proc/mtd")
        parts = re.findall(
            r'^(mtd\d+):\s+([0-9a-f]+)\s+[0-9a-f]+\s+"?([^"\n]*)"?', mtd, re.MULTILINE
        )
        out = []
        for dev, size, name in parts:
            label = re.sub(r"[^\w.-]", "_", name) or dev
            path = self.out / "nand" / f"{dev}-{label}.bin"
            path.parent.mkdir(exist_ok=True)
            print(f"backup: {dev} {label} ({int(size, 16) >> 10} KB)", flush=True)
            data = self.ssh(
                f"nanddump --bb padbad -f - /dev/{dev} 2>/dev/null",
                binary=True,
                timeout=1800,
            )
            path.write_bytes(data)
            local = hashlib.md5(data).hexdigest()
            remote = self.ssh(
                f"nanddump --bb padbad -f - /dev/{dev} 2>/dev/null | md5sum",
                timeout=1800,
            ).split()[:1]
            ok = remote == [local] and len(data) == int(size, 16)
            out.append(
                f"- {dev} {name}: {len(data)} bytes, md5 {local} "
                f"{'matches' if ok else 'MISMATCH ' + str(remote)}"
            )
        self.section("NAND backup", out or ["- no partitions in /proc/mtd"])

    def run(self):
        steps = [("facts", self.step_facts), ("log", self.step_log)]
        if not self.a.no_streams:
            steps.append(("streams", self.step_streams))
        if self.a.guided:
            steps.append(("guided", self.step_guided))
        if self.a.backup:
            steps.append(("backup", self.step_backup))
        for name, fn in steps:
            try:
                fn()
            except Exception as e:  # noqa: BLE001
                self.section(f"{name}: failed", [f"- {type(e).__name__}: {e}"])
        md = [
            f"# Probe of {self.host}",
            "",
            (
                f"{datetime.now(UTC).strftime('%Y-%m-%d %H:%M:%SZ')}. "
                "Raw data next to this file; the code's `Open:` notes say what each part answers."
            ),
            "",
        ]
        for title, lines in self.summary:
            md += [f"## {title}", ""] + lines + [""]
        self.save("summary.md", "\n".join(md))
        print(f"\nWrote {self.out}/summary.md")


def log_msg(line, limit=160):
    """The message part of a bridge log line (after its timestamp)."""
    msg = line[27:].strip()
    return msg if limit is None else msg[:limit]


def unhex(hexdata):
    """Decode logged hex bytes, or b"" if it is not valid even-length hex."""
    try:
        return bytes.fromhex(hexdata) if len(hexdata) % 2 == 0 else b""
    except ValueError:
        return b""


def ai_frames(frames):
    return [
        f
        for f in frames
        if f.get("msg") == "8011" and f["dir"] == "<-" and f.get("data")
    ]


def stream_meta(res):
    """The JSON-serializable stream capture result (raw bytes left out)."""
    return {k: v for k, v in res.items() if k not in ("header_bytes", "data")}


def words(hexdata, n=3):
    """The first `n` little-endian u32s of a bus payload as the bridge logs
    it (hex with the trailing zero bytes cut)."""
    b = (
        bytes.fromhex(hexdata[: n * 8].ljust(n * 8, "0"))
        if len(hexdata) % 2 == 0
        else b""
    )
    return [int.from_bytes(b[i : i + 4], "little") for i in range(0, len(b), 4)]


def main():
    p = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__.split("\n\n", 1)[1],
    )
    p.add_argument("target", help="SSH target, e.g. root@192.168.1.50")
    p.add_argument("-p", "--port", type=int, help="SSH port")
    p.add_argument("-i", "--identity", help="SSH key")
    p.add_argument(
        "-o", "--ssh-opt", action="append", default=[], help="extra ssh -o option"
    )
    p.add_argument(
        "--no-streams", action="store_true", help="skip the stream-buffer capture"
    )
    p.add_argument(
        "--stream-bytes",
        type=int,
        default=256 * 1024,
        help="max bytes per stream-buffer window (default 262144)",
    )
    p.add_argument(
        "--guided",
        action="store_true",
        help="interactive tests (asks before tone and to press/cover things)",
    )
    p.add_argument("--backup", action="store_true", help="dump every flash partition")
    p.add_argument("--out", help="output directory")
    Probe(p.parse_args()).run()


if __name__ == "__main__":
    main()
