"""Unit tests for probe/parsers.py on captured stream-buffer and bus bytes."""

import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import parsers as P

# Main-stream keyframe extended header captured from the emulated camera
# (152 bytes; contains the `lz4 ` TLV marker).
KEY_EXTRA = bytes.fromhex(
    "2227226b3601c300ff8900010b00010800f07de010000000"
    "000278000104006c7a3420026e0004224d186440a75b000000f006"
    "01c000011d00010800ba292c0f00000000050800620800bf000000"
    "0304002002a0010420000c1f0220000c1f0320002c1f0540000c1f"
    "02c300af2f03c486018f1f2126020bf00307010000040b00fc08"
    "000005e80304004805000000004ec7af4200000000"
)
# A 16 kHz mono AAC-LC ADTS frame header as device writes it (256 B frame).
ADTS_HEADER = bytes.fromhex("fff960402001fc012c3581a21b083842")


def video_frame(extra, payload=b"\x00\x00\x00\x01\x65\x88\x84", kind="0"):
    h = bytearray(24)
    h[0] = ord("0")
    h[1] = ord(kind)
    h[2:4] = b"dc"
    h[4:8] = b"H264"
    struct.pack_into("<I", h, 8, len(payload))
    struct.pack_into("<H", h, 12, len(extra))
    struct.pack_into("<Q", h, 16, 2_000_000)
    body = payload + b"\0" * (P.align8(len(payload)) - len(payload))
    return bytes(h) + extra + body


def audio_frame(adts):
    h = bytearray(8)
    h[0] = ord("0")
    h[1] = ord("5")
    h[2:4] = b"wb"
    struct.pack_into("<H", h, 4, len(adts))
    struct.pack_into("<H", h, 6, len(adts))
    body = adts + b"\0" * (P.align8(len(adts)) - len(adts))
    return bytes(h) + body


class StreamTests(unittest.TestCase):
    def test_stream_header_and_keyframes(self):
        h = bytearray(P.HEADER_SIZE)
        struct.pack_into("<I", h, 0x00, 0)
        struct.pack_into("<I", h, 0x04, 0)
        struct.pack_into("<I", h, 0x4C, 131072)
        struct.pack_into("<I", h, 0x50, 56)
        struct.pack_into("<I", h, 0x54, 1)
        struct.pack_into("<I", h, 0x58, 7340032)
        struct.pack_into("<I", h, 0x5C, 2986312)
        struct.pack_into("<I", h, 0x60, 1)
        struct.pack_into("<I", h, 0xB68, 47)
        struct.pack_into("<I", h, 0xB6C, 2)
        struct.pack_into("<I", h, 0x2B8C, 2)
        struct.pack_into("<I", h, 0x2BC8, 0x2BD0)
        off = 0xB70 + 47 * 0x20
        struct.pack_into("<II", h, off, 2939008, 1)
        struct.pack_into("<Q", h, off + 0x10, 1234)
        info = P.parse_stream_header(bytes(h))
        self.assertEqual(
            (info["mode"], info["block_size"], info["block_count"]), (2, 131072, 56)
        )
        self.assertEqual(info["data_size"], 7340032)
        self.assertEqual(info["header_size"], 0x2BD0)
        kfs = P.parse_keyframes(bytes(h))
        self.assertEqual(len(kfs), 2)
        self.assertEqual(
            (kfs[0]["pos"], kfs[0]["cycle"], kfs[0]["pts"]), (2939008, 1, 1234)
        )
        win = P.visible_window(info, kfs[:1], 1024 * 1024)
        self.assertTrue(win["aligned"])
        self.assertEqual(win["start"], 2939008)
        self.assertEqual(win["length"], 2986312 - 2939008)

    def test_frames_and_extended_header(self):
        data = video_frame(KEY_EXTRA, b"\x00\x00\x00\x01\x65\x88\x84", "0")
        data += video_frame(b"\xff\x60\x00\x01", b"\x00\x00\x00\x01\x41\x9a", "1")
        data += audio_frame(ADTS_HEADER + b"\0" * (256 - len(ADTS_HEADER)))
        frames, consumed, err = P.parse_frames(data)
        self.assertIsNone(err)
        self.assertEqual(consumed, len(data))
        self.assertEqual(len(frames), 3)
        v, nk, a = frames
        self.assertEqual(
            (v["kind"], v["keyframe"], v["fourcc"]), ("video", True, "H264")
        )
        self.assertEqual(
            (v["payload_len"], v["extra_len"], v["pts"]), (7, 152, 2_000_000)
        )
        self.assertEqual(v["extra_hex"], KEY_EXTRA.hex())
        self.assertIn(5, v["nal_types"])  # IDR
        self.assertGreaterEqual(bytes.fromhex(v["extra_hex"]).find(b"lz4 "), 0)
        self.assertEqual((nk["keyframe"], nk["extra_len"]), (False, 4))
        self.assertEqual(
            (a["format_index"], a["format_char"], a["payload_len"]), (4, "5", 256)
        )
        adts = a["adts"]
        self.assertEqual(
            (adts["object_type"], adts["rate"], adts["channels"], adts["frame_len"]),
            (2, 16000, 1, 256),
        )
        self.assertEqual(adts["samples"], 1024)
        self.assertEqual(P.parse_adts_header(ADTS_HEADER), adts)

    def test_scan_finds_frame_after_mid_frame_start(self):
        data = b"\xaa\xbb\xcc" + video_frame(b"", b"\x00\x00\x00\x01\x41\x9a")
        frames, consumed, skipped, err = P.scan_frames(data)
        self.assertIsNone(err)
        self.assertEqual(len(frames), 1)
        self.assertEqual(skipped, 3)
        self.assertEqual(consumed, len(data))
        self.assertEqual(frames[0]["nal_types"], [1])


class BusAndFactsTests(unittest.TestCase):
    def test_sysvipc_and_maps(self):
        text = (
            "       key      shmid perms       size  cpid  lpid nattch\n"
            "        16          0   600      11216   413   414      9\n"
            "       512      32769   600    7351456   413   414      9\n"
        )
        rows = P.parse_sysvipc_shm(text)
        self.assertEqual(len(rows), 2)
        self.assertEqual(
            (rows[0]["key"], rows[0]["size"], rows[0]["nattch"]), (16, 11216, 9)
        )
        self.assertEqual(P.shm_label(0x10), "stream 0 header")
        self.assertEqual(P.shm_label(0x200), "stream 0 data")
        maps = (
            "64fee000-656f1000 rwxs 00000000 00:05 32769 /SYSV00000200 (deleted)\n"
            "656f1000-656f4000 rwxs 00000000 00:05 0 /SYSV00000010 (deleted)\n"
        )
        parsed = P.parse_proc_maps(maps)
        self.assertEqual([m["shm_key"] for m in parsed], [0x200, 0x10])
        self.assertEqual(parsed[0]["end"] - parsed[0]["start"], 0x703000)

    def test_8011_ai_boxes(self):
        d = bytearray(1320)
        struct.pack_into("<I", d, 0, 0)
        struct.pack_into("<I", d, 4, 1 << 18)

        def put(off, w, h, recs):
            struct.pack_into("<HH", d, off, w, h)
            struct.pack_into("<I", d, off + 24, len(recs))
            for i, (x1, y1, x2, y2, state) in enumerate(recs):
                r = off + 28 + i * 14
                struct.pack_into("<HHHHHH", d, r, x1, y1, x2, y2, 85, 1)
                d[r + 12] = state

        put(16, 1000, 500, [(100, 50, 300, 150, 1), (10, 10, 20, 20, 0)])
        put(272, 1000, 1000, [(400, 400, 600, 600, 1)])
        info = P.parse_ai_8011(bytes(d))
        self.assertEqual(info["channel"], 0)
        self.assertEqual(info["state"], 1 << 18)
        self.assertEqual(info["bits"], ["person"])
        person = info["buffers"][0]
        self.assertEqual(
            (person["width"], person["height"], person["count"]), (1000, 500, 2)
        )
        active = [r for r in person["records"] if r["state"]]
        self.assertEqual(len(active), 1)
        self.assertEqual(active[0]["norm"], {"x": 0.1, "y": 0.1, "w": 0.2, "h": 0.2})
        vehicle = info["buffers"][1]
        self.assertEqual(
            vehicle["records"][0]["norm"], {"x": 0.4, "y": 0.4, "w": 0.2, "h": 0.2}
        )
        # Short (trailing-zero-trimmed) log payloads pad back to 1320.
        trimmed = bytes(d[: 16 + 28 + 14])
        self.assertEqual(len(P.parse_ai_8011(trimmed)["buffers"]), 5)

    def test_dvr_ai_type_and_snapshot_log(self):
        xml = '<dvr display_type_info="Reolink Video Doorbell WiFi" ai_type="23" talk_sample_rate="16000">'
        attrs = P.parse_dvr_attrs(xml)
        self.assertEqual(attrs["ai_type"], "23")
        self.assertEqual(attrs["ai_types"], ["person", "vehicle", "animal"])
        self.assertEqual(
            P.parse_dvr_attrs('<dvr ai_type="0x48">')["ai_types"], ["face", "package"]
        )
        lines = [
            (
                "2026-12-16T05:48:32.565920Z DEBUG ringer::reolink::snap: "
                "bus <- snapshot len=77391 declared=77391 reply_ms=1875 total_ms=1948 "
                "path=/mnt/tmp/01_1.jpg"
            )
        ]
        snaps = P.parse_snapshot_logs(lines)
        self.assertEqual(len(snaps), 1)
        self.assertEqual(
            (snaps[0]["len"], snaps[0]["declared"], snaps[0]["reply_ms"]),
            (77391, 77391, 1875),
        )


if __name__ == "__main__":
    unittest.main()
