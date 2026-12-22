"""Parsers for probe.py: the camera's shared-memory stream buffers, the 8011 AI
message, ADTS AAC, sysvipc, dvr.xml and the bridge's snapshot log. Kept pure
(bytes/text in, dicts/lists out) so they can be tested on captured bytes.
"""

import re
import struct

AAC_RATES = [
    96000,
    88200,
    64000,
    48000,
    44100,
    32000,
    24000,
    22050,
    16000,
    12000,
    11025,
    8000,
    7350,
]

AI_BUFFERS = [
    ("people", 16),
    ("vehicle", 272),
    ("dog_cat", 528),
    ("face", 784),
    ("package", 1040),
]
AI_BITS = [
    (18, "person"),
    (19, "vehicle"),
    (20, "face"),
    (22, "dog_cat"),
    (24, "package"),
]
DVR_AI_BITS = [
    (2, "person"),
    (4, "vehicle"),
    (8, "face"),
    (16, "animal"),
    (64, "package"),
]


def u16(b, off):
    return struct.unpack_from("<H", b, off)[0]


def u32(b, off):
    return struct.unpack_from("<I", b, off)[0]


def u64(b, off):
    return struct.unpack_from("<Q", b, off)[0]


def align8(n):
    return (n + 7) & ~7


def parse_sysvipc_shm(text):
    """Rows from /proc/sysvipc/shm: key, shmid, size, nattch, cpid, lpid."""
    rows = []
    for line in text.splitlines():
        cols = line.split()
        if len(cols) < 7 or not cols[0].isdigit():
            continue
        try:
            key, shmid, _perms, size, cpid, lpid, nattch = (int(c) for c in cols[:7])
        except ValueError:
            continue
        rows.append(
            {
                "key": key,
                "shmid": shmid,
                "size": size,
                "cpid": cpid,
                "lpid": lpid,
                "nattch": nattch,
            }
        )
    return rows


def shm_label(key):
    """Name a stream-buffer key (channel 0 layout as in bridge/src/reolink/streambuf.rs)."""
    if 0x10 <= key <= 0x1F:
        return f"stream {key - 0x10} header"
    if 0x200 <= key <= 0x20F:
        return f"stream {key - 0x200} data"
    return ""


def parse_proc_maps(text):
    """Mappings in /proc/<pid>/maps, with the SysV key when the path is one."""
    out = []
    for line in text.splitlines():
        parts = line.split(None, 5)
        if len(parts) < 5:
            continue
        m = re.match(r"^([0-9a-f]+)-([0-9a-f]+)$", parts[0])
        if not m:
            continue
        path = parts[5] if len(parts) > 5 else ""
        shm = re.search(r"/SYSV([0-9a-fA-F]{8})", path)
        out.append(
            {
                "start": int(m.group(1), 16),
                "end": int(m.group(2), 16),
                "perms": parts[1],
                "inode": int(parts[4]),
                "path": path,
                "shm_key": int(shm.group(1), 16) if shm else None,
            }
        )
    return out


def parse_maps_sections(facts):
    """All `maps <proc> <pid>` sections from facts, tagged with pid/proc."""
    out = []
    for name, text in facts.items():
        if not name.startswith("maps "):
            continue
        bits = name.split()
        if len(bits) < 3:
            continue
        proc, pid = bits[1], bits[2]
        for m in parse_proc_maps(text):
            m = dict(m)
            m["proc"] = proc
            m["pid"] = int(pid) if pid.isdigit() else None
            out.append(m)
    return out


HEADER_SIZE = 0x2BD0
OFF_KFRAME_HEAD = 0xB68
OFF_KFRAME_COUNT = 0xB6C
OFF_KFRAME_BASE = 0xB70
KFRAME_ENTRY = 0x20


def parse_stream_header(b):
    """Header fields from the 0x2bd0-byte stream-buffer header segment."""
    if len(b) < HEADER_SIZE:
        raise ValueError(f"stream header is {len(b)} bytes, expected {HEADER_SIZE}")
    return {
        "channel": u32(b, 0x00),
        "stream": u32(b, 0x04),
        "encoder": u32(b, 0x08),
        "block_size": u32(b, 0x4C),
        "block_count": u32(b, 0x50),
        "readers": u32(b, 0x54),
        "data_size": u32(b, 0x58),
        "write_pos": u32(b, 0x5C),
        "write_cycle": u32(b, 0x60),
        "parse_cycle": u32(b, 0x64),
        "parse_pos": u32(b, 0x68),
        "info_len": u32(b, 0x888),
        "info_cap": u32(b, 0x884),
        "kframe_head": u32(b, OFF_KFRAME_HEAD),
        "kframe_count": u32(b, OFF_KFRAME_COUNT),
        "mode": u32(b, 0x2B8C),
        "initialised": u32(b, 0x2B90),
        "serial": u32(b, 0x2BBC),
        "cur_pts": u64(b, 0x2BC0),
        "header_size": u32(b, 0x2BC8),
        "camera_stat": u32(b, 0x2BCC),
    }


def parse_keyframes(header):
    """Keyframe entries from the header's ring list (oldest first)."""
    head = u32(header, OFF_KFRAME_HEAD)
    count = min(u32(header, OFF_KFRAME_COUNT), 256)
    out = []
    for i in range(count):
        idx = (head + i) & 0xFF
        off = OFF_KFRAME_BASE + idx * KFRAME_ENTRY
        out.append(
            {
                "pos": u32(header, off),
                "cycle": u32(header, off + 4),
                "time": u32(header, off + 8),
                "pts": u64(header, off + 0x10),
                "serial": u32(header, off + 0x18),
            }
        )
    return out


def ring_distance(data_size, pos, cycle, vis_pos, vis_cycle):
    """Bytes from (pos, cycle) to the visible end, or -1 if not in the ring."""
    if cycle == vis_cycle:
        return vis_pos - pos if vis_pos >= pos else -1
    if (vis_cycle - cycle) & 0xFFFFFFFF == 1:
        return data_size - pos + vis_pos
    return -1


def visible_window(header, keyframes, max_bytes):
    """Pick a recent frame-aligned start and length to read from the ring.

    Prefers the oldest keyframe within max_bytes of the visible end, so the
    window holds whole frames (including audio); if no keyframe is that close,
    reads from the newest keyframe up to max_bytes. Falls back to scanning the
    last max_bytes when there is no keyframe list.
    """
    ds = header["data_size"]
    if header["mode"] == 0:
        vis_pos, vis_cycle = header["parse_pos"], header["parse_cycle"]
    else:
        vis_pos, vis_cycle = header["write_pos"], header["write_cycle"]
    valid = []
    for kf in keyframes:
        d = ring_distance(ds, kf["pos"], kf["cycle"], vis_pos, vis_cycle)
        if 0 < d < ds:
            valid.append((d, kf))
    if valid:
        within = [v for v in valid if v[0] <= max_bytes]
        d, kf = (
            max(within, key=lambda v: v[0])
            if within
            else min(valid, key=lambda v: v[0])
        )
        return {
            "start": kf["pos"],
            "cycle": kf["cycle"],
            "length": min(d, max_bytes),
            "available": d,
            "aligned": True,
            "visible_pos": vis_pos,
            "visible_cycle": vis_cycle,
        }
    if vis_pos == 0 and vis_cycle == 0:
        return {
            "start": 0,
            "cycle": 0,
            "length": 0,
            "available": 0,
            "aligned": False,
            "visible_pos": vis_pos,
            "visible_cycle": vis_cycle,
        }
    length = min(max_bytes, ds)
    return {
        "start": (vis_pos - length) % ds if ds else 0,
        "cycle": vis_cycle,
        "length": length,
        "available": length,
        "aligned": False,
        "visible_pos": vis_pos,
        "visible_cycle": vis_cycle,
    }


def parse_adts_header(b):
    """Fields of an ADTS AAC frame header, or None if it isn't one."""
    if len(b) < 7 or b[0] != 0xFF or (b[1] & 0xF6) != 0xF0:
        return None
    profile = (b[2] >> 6) & 3
    rate_index = (b[2] >> 2) & 0x0F
    channels = ((b[2] & 1) << 2) | ((b[3] >> 6) & 3)
    frame_len = ((b[3] & 3) << 11) | (b[4] << 3) | (b[5] >> 5)
    blocks = (b[6] & 3) + 1
    return {
        "sync": f"{b[0]:02x}{b[1]:02x}",
        "protection_absent": bool(b[1] & 1),
        "profile": profile,
        "object_type": profile + 1,
        "rate_index": rate_index,
        "rate": AAC_RATES[rate_index] if rate_index < len(AAC_RATES) else None,
        "channels": channels,
        "frame_len": frame_len,
        "blocks": blocks,
        "samples": 1024 * blocks,
        "header_hex": b[:7].hex(),
    }


def split_adts(data):
    """Split a buffer of ADTS AAC frames into whole frames."""
    frames = []
    i = 0
    while i + 7 <= len(data):
        h = parse_adts_header(data[i:])
        if not h:
            break
        n = h["frame_len"]
        if n < 7 or i + n > len(data):
            break
        frames.append(data[i : i + n])
        i += n
    return frames


def annex_b_nal_types(payload, codec_char):
    """NAL unit types in an Annex B payload ('0' H.264, '1' H.265)."""
    out = []
    i = 0
    n = len(payload)
    while i + 3 <= n:
        if payload[i] == 0 and payload[i + 1] == 0 and payload[i + 2] == 1:
            start = i + 3
            if start >= n:
                break
            h = payload[start]
            out.append(((h >> 1) & 0x3F) if codec_char == "1" else (h & 0x1F))
            i = start + 1
        else:
            i += 1
    return out


def parse_frames(data, max_frames=None):
    """Parse contiguous stream-buffer frames from `data`.

    Returns (frames, consumed, error). A frame carries the 24-byte video or
    8-byte audio header plus extra bytes and payload; payloads are summarized
    (preview, NAL types, ADTS header) rather than kept whole.
    """
    frames = []
    off = 0
    err = None
    while max_frames is None or len(frames) < max_frames:
        if off + 8 > len(data):
            break
        h = data[off : off + 24]
        tag = u16(h, 2)
        if tag == 0x6364:
            if len(h) < 24:
                err = "truncated video header"
                break
            codec = chr(h[0])
            kind = chr(h[1])
            if (
                codec not in "01"
                or kind not in "015"
                or h[4:8] not in (b"H264", b"H265")
            ):
                err = f"bad video header at {off}"
                break
            plen = u32(h, 8)
            elen = u16(h, 12)
            total = 24 + elen + align8(plen)
            if total <= 24 or off + total > len(data):
                err = f"incomplete video frame at {off}: need {total}"
                break
            extra = data[off + 24 : off + 24 + elen]
            payload = data[off + 24 + elen : off + 24 + elen + plen]
            frames.append(
                {
                    "kind": "video",
                    "codec_char": codec,
                    "kind_char": kind,
                    "keyframe": kind == "0",
                    "fourcc": h[4:8].decode("ascii", "replace"),
                    "payload_len": plen,
                    "extra_len": elen,
                    "total": total,
                    "pts": u64(h, 16),
                    "extra_hex": extra.hex(),
                    "payload_preview": payload[:16].hex(),
                    "nal_types": annex_b_nal_types(payload, codec)[:32],
                }
            )
        elif tag == 0x6277:
            codec = chr(h[0])
            fmt = chr(h[1])
            if not ("0" <= codec <= "O") or not ("1" <= fmt <= "5"):
                err = f"bad audio header at {off}"
                break
            plen = u16(h, 4)
            total = 8 + align8(plen)
            if off + total > len(data):
                err = f"incomplete audio frame at {off}: need {total}"
                break
            payload = data[off + 8 : off + 8 + plen]
            frames.append(
                {
                    "kind": "audio",
                    "codec_char": codec,
                    "format_char": fmt,
                    "format_index": ord(fmt) - ord("1"),
                    "payload_len": plen,
                    "total": total,
                    "payload_preview": payload[:16].hex(),
                    "adts": parse_adts_header(payload),
                }
            )
        else:
            err = f"bad frame tag 0x{tag:04x} at {off}"
            break
        off += frames[-1]["total"]
    return frames, off, err


def scan_frames(data, max_frames=None):
    """Find the first valid frame header in `data` and parse from there."""
    for off in range(max(0, len(data) - 7)):
        h = data[off : off + 8]
        if len(h) < 8:
            break
        if h[0] not in b"01" or u16(h, 2) not in (0x6364, 0x6277):
            continue
        if h[2:4] == b"dc" and h[4:8] not in (b"H264", b"H265"):
            continue
        frames, consumed, err = parse_frames(data[off:], max_frames)
        if frames:
            return frames, off + consumed, off, err
    return [], 0, None, "no frame header found"


def parse_ai_8011(data):
    """Decode a 1320-byte MSG_ENC_AI_STAT_MODIFY payload as bus.rs reads it."""
    raw = bytes(data)
    if len(raw) < 1320:
        raw = raw + b"\0" * (1320 - len(raw))
    state = u32(raw, 4)
    out = {
        "length": len(data),
        "padded_length": len(raw),
        "channel": u32(raw, 0),
        "state": state,
        "bits": [name for bit, name in AI_BITS if state & (1 << bit)],
        "buffers": [],
    }
    for name, off in AI_BUFFERS:
        b = raw[off : off + 256]
        w, h = u16(b, 0), u16(b, 2)
        count = u32(b, 24)
        records = []
        for i in range(min(count, 16)):
            r = b[28 + i * 14 : 28 + (i + 1) * 14]
            if len(r) < 14:
                break
            x1, y1, x2, y2 = u16(r, 0), u16(r, 2), u16(r, 4), u16(r, 6)
            rec = {
                "x1": x1,
                "y1": y1,
                "x2": x2,
                "y2": y2,
                "score": u16(r, 8),
                "class": u16(r, 10),
                "state": r[12],
            }
            if w and h:
                xmin = max(0, min(x1, x2, w))
                xmax = max(0, min(max(x1, x2), w))
                ymin = max(0, min(y1, y2, h))
                ymax = max(0, min(max(y1, y2), h))
                if xmax > xmin and ymax > ymin:
                    rec["norm"] = {
                        "x": round(xmin / w, 4),
                        "y": round(ymin / h, 4),
                        "w": round((xmax - xmin) / w, 4),
                        "h": round((ymax - ymin) / h, 4),
                    }
            records.append(rec)
        out["buffers"].append(
            {
                "type": name,
                "width": w,
                "height": h,
                "count": count,
                "records": records,
            }
        )
    return out


def parse_dvr_attrs(xml_text):
    """Selected dvr.xml attributes (the ones the bridge or probe reads)."""
    keys = [
        "display_type_info",
        "ai_type",
        "default_audio_type",
        "talk_sample_rate",
        "talk_samples_perframe",
        "support_ai_alarm_crop_yuv_stream",
        "support_ai_roi_crop_yuv_stream",
        "support_aac_audio",
        "btn_audio_format_list",
    ]
    out = {}
    for key in keys:
        m = re.search(rf'(?:^|\s){re.escape(key)}="([^"]*)"', xml_text)
        if m:
            out[key] = m.group(1)
    if "ai_type" in out:
        try:
            mask = int(out["ai_type"], 0)
            out["ai_types"] = [name for bit, name in DVR_AI_BITS if mask & bit]
        except ValueError:
            out["ai_types"] = []
    return out


def parse_snapshot_logs(lines):
    """The bridge's `bus <- snapshot` debug lines (snap.rs)."""
    out = []
    rx = re.compile(r"len=(\d+) declared=(\d+) reply_ms=(\d+) total_ms=(\d+)")
    for line in lines:
        if "bus <- snapshot" not in line:
            continue
        m = rx.search(line)
        if not m:
            continue
        out.append(
            {
                "time": line[:19],
                "len": int(m.group(1)),
                "declared": int(m.group(2)),
                "reply_ms": int(m.group(3)),
                "total_ms": int(m.group(4)),
            }
        )
    return out
