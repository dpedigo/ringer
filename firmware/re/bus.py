#!/usr/bin/env python3
"""bus.py: what the stock firmware sends on its message bus
(bridge/src/reolink/bus.rs), recorded by running it in the sandbox
(sandbox/sandbox.sh, which unpacks the firmware in fw/ the first time).

  bus.py capture <commands.json> [<out.jsonl>]
      run the stock router and cgiserver.cgi, send each HTTP API command in
      commands.json and record every bus frame (default out:
      work/bus-capture.jsonl)
  bus.py dump <capture.jsonl> [<command>...] [-a]
      print a capture, by command; heartbeats only with -a
  bus.py fieldmap <spec.json> [--capture <out.jsonl> | --from <capture.jsonl>]
      where each HTTP API field lives in the bus structs
  bus.py names
      the message and module names (work/re/bus-names.tsv), which capture
      makes when missing

commands.json is a list of {"cmd": ..., "param": {...}, "action": 0}, with
optional "wait" (seconds after the call, default 1); an Upgrade command sends
"file" (as "name"), and runs the stock `upgrade` process on a fake download
partition. A capture holds every frame plus a marker per command and its
HTTP reply.

spec.json (fieldmap) is a list of {"cmd": "SetPowerLed", "key": "PowerLed",
"base": {...}, "field": "eDoorbellLightState", "values": ["On", "Off", ...]}:
one Set per value (base with `field` set; dotted paths reach into objects) is
captured, then the *_SET payloads are compared per bus message: the bytes that
change between values are the field, shown with the u8/u16/u32 little-endian
value each step wrote there.

The sandbox also runs two internal commands: `bus.py proxy <log> [names]`
logs the bus between router and its clients, and `bus.py drive <log>
<commands.json>` sends the commands to cgiserver.
"""

import argparse
import copy
import json
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from pathlib import Path

HERE = Path(__file__).resolve().parent
FW = HERE.parent
WORK = FW / "work"
SANDBOX = FW / "sandbox"
NAMES = WORK / "re/bus-names.tsv"


def fail(msg):
    sys.exit(f"bus.py: {msg}")


# --- names -------------------------------------------------------------------


def names():
    """Every stock binary registers the same table: read `device`'s
    rpc_add_msg_name / rpc_add_mod_name calls ("ldr r1, [pc,#n] @ lit" +
    "mov(w) r0, #id" + bl)."""
    if subprocess.run([SANDBOX / "sandbox.sh", "--prepare"], check=False).returncode:
        fail("sandbox.sh could not prepare the firmware")
    elf = WORK / "app-x/device"
    objdump = shutil.which("llvm-objdump") or fail("llvm-objdump not found")
    NAMES.parent.mkdir(parents=True, exist_ok=True)
    dis = NAMES.parent / "device.dis"
    if not dis.exists() or dis.stat().st_size == 0:
        with dis.open("w") as out:
            subprocess.run(
                [objdump, "-d", "--no-show-raw-insn", "--triple=armv7", elf],
                stdout=out,
                check=True,
            )
    f = elf.read_bytes()
    (e_phoff,) = struct.unpack_from("<I", f, 0x1C)
    (n,) = struct.unpack_from("<H", f, 0x2C)
    segs = []
    for i in range(n):
        t, off, va, _, fsz, *_ = struct.unpack_from("<8I", f, e_phoff + 32 * i)
        if t == 1:  # PT_LOAD
            segs.append((off, va, fsz))

    def file_off(v):
        return next((off + v - va for off, va, fsz in segs if va <= v < va + fsz), None)

    def string_at(v):
        o = file_off(v)
        return f[o : f.find(b"\0", o)].decode("latin1")

    # One name per id: the first registered (two ids have a second).
    found = {}
    r0 = r1 = None
    for line in dis.read_text().splitlines():
        m = re.search(r"ldr\s+r1, \[pc, #-?(?:0x)?[0-9a-f]+\]\s+@ (0x[0-9a-f]+)", line)
        if m:
            r1 = struct.unpack_from("<I", f, file_off(int(m.group(1), 16)))[0]
            continue
        m = re.search(r"\bmovw?\s+r0, #(0x[0-9a-f]+|\d+)$", line.strip())
        if m:
            r0 = int(m.group(1), 0)
            continue
        m = re.search(r"bl\s.*<rpc_add_(mod|msg)_name", line)
        if m and r0 is not None and r1 is not None:
            found.setdefault((m.group(1), r0), string_at(r1))
            r0 = None
    NAMES.write_text("".join(f"{k} {i} {s}\n" for (k, i), s in sorted(found.items())))
    msgs = sum(k == "msg" for k, _ in found)
    print(f"bus.py: {msgs} messages, {len(found) - msgs} modules in {NAMES}")


def load_names(path):
    msgs, mods = {}, {}
    if path and os.path.exists(path):
        for line in Path(path).read_text().splitlines():
            kind, num, name = line.split(None, 2)
            (msgs if kind == "msg" else mods)[int(num)] = name.strip()
    return msgs, mods


# --- capture -----------------------------------------------------------------


def capture(cmds, out):
    """Run router, this proxy in front of it, cgiserver (and upgrade, for an
    Upgrade command) in a fresh sandbox, and drive the commands through."""
    if not NAMES.exists():
        names()
    cmds, out = Path(cmds).resolve(), Path(out).resolve()
    upgrade = any(s["cmd"] == "Upgrade" for s in json.loads(cmds.read_text()))
    me = Path(__file__).resolve()
    arm = SANDBOX / "arm.sh"
    fcgi = f"python3 {SANDBOX / 'fcgi.py'}"
    preload = "GUEST_LD_PRELOAD=/mnt/tmp/mtdshim.so " if upgrade else ""
    # cgiserver hands an Upgrade to upgrade over /dev/UPGRADE_PIP: wait for it.
    start_upgrade = (
        f"""{preload}{arm} ./upgrade > /mnt/tmp/upgrade.out 2>&1 &
upid=$!
i=0
while [ $i -lt 300 ] && [ ! -S /dev/UPGRADE_PIP ]; do sleep 0.1; i=$((i + 1)); done
sleep 1"""
        if upgrade
        else ""
    )
    # The sandbox root is read-only: the log goes in its scratch /mnt/tmp and
    # is copied out after.
    script = f"""
log=/mnt/tmp/capture.jsonl
{arm} ./router > /mnt/tmp/router.out 2>&1 &
rpid=$!
python3 {me} proxy $log {NAMES} &
ppid=$!
sleep 3
{preload}{fcgi} serve {arm} > /mnt/tmp/cgi.out 2>&1 &
cpid=$!
upid=
{start_upgrade}
sleep 8
python3 {me} drive $log {cmds}
kill $cpid $ppid $rpid $upid 2>/dev/null || true
"""
    with tempfile.TemporaryDirectory(prefix="bus-capture.") as state:
        env = {**os.environ, "BUS_STATE": state}
        if upgrade:
            env["FAKE_MTD"] = "1"
        r = subprocess.run(
            [SANDBOX / "sandbox.sh", "/bin/sh", "-c", script], env=env, check=False
        )
        tmp = Path(state, "tmp")
        if os.environ.get("CAPTURE_LOGS"):
            logs = Path(os.environ["CAPTURE_LOGS"])
            logs.mkdir(parents=True, exist_ok=True)
            for f in tmp.glob("*.out"):
                shutil.copy(f, logs)
        if r.returncode or not (tmp / "capture.jsonl").exists():
            fail(
                f"the capture failed (exit {r.returncode}); CAPTURE_LOGS=<dir> keeps the logs"
            )
        out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(tmp / "capture.jsonl", out)
    frames = sum('"dir"' in line for line in out.read_text().splitlines())
    print(f"bus.py: {frames} frames in {out}")


# --- proxy (in the sandbox) --------------------------------------------------

MAGIC = 0xA5F32C6D
HDR = struct.Struct("<9I")  # magic, packet id, timeout, flag, from, to, ack, ret, len
REAL = "/dev/ROUT.real"


class Log:
    def __init__(self, path, names):
        self.f = open(path, "a", buffering=1)  # noqa: SIM115 (the log, open for the run)
        self.lock = threading.Lock()
        self.msgs, self.mods = names

    def frame(self, conn, way, h, body):
        magic, pid, tmo, flag, frm, to, ack, ret, ln = h
        rec = {
            "t": round(time.time(), 3),
            "conn": conn,
            "dir": way,
            "pid": pid,
            "timeout": tmo,
            "flag": flag,
            "from": frm,
            "to": to,
            "from_name": self.mods.get(frm),
            "to_name": self.mods.get(to),
            "ack": ack,
            "ret": struct.unpack("<i", struct.pack("<I", ret))[0],
            "len": ln,
        }
        if len(body) >= 20:
            msg, _, mask, plen = struct.unpack_from("<IIQI", body)
            rec.update(
                msg=msg,
                name=self.msgs.get(msg),
                chn=mask,
                plen=plen,
                data=body[20 : 20 + plen].hex(),
            )
        else:
            rec["raw"] = body.hex()
        if magic != MAGIC:
            rec["bad_magic"] = magic
        with self.lock:
            self.f.write(json.dumps(rec) + "\n")

    def note(self, **kw):
        with self.lock:
            self.f.write(json.dumps({"t": round(time.time(), 3), **kw}) + "\n")


def recv_exact(s, n):
    b = bytearray()
    while len(b) < n:
        c = s.recv(n - len(b))
        if not c:
            return None
        b += c
    return bytes(b)


def pump(src, dst, log, conn, way):
    try:
        while True:
            h = recv_exact(src, HDR.size)
            if h is None:
                break
            fields = HDR.unpack(h)
            body = recv_exact(src, fields[8]) if fields[8] else b""
            if body is None:
                break
            log.frame(conn, way, fields, body)
            dst.sendall(h + body)
    except OSError as e:
        log.note(conn=conn, event=f"{way} error: {e}")
    finally:
        log.note(conn=conn, event=f"{way} closed")
        for s in (src, dst):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


def proxy(path, names_path):
    """Log every frame, both ways: moves router's socket to /dev/ROUT.real,
    listens on /dev/ROUT itself and connects each client through. Clients
    already connected keep their direct connection, so this starts before
    the processes to watch. A frame's record: time, connection, direction
    (`up` client -> router, `down` router -> client), the header fields, the
    message id, name and channel mask, and the payload in full (hex)."""
    log = Log(path, load_names(names_path))
    for _ in range(100):
        if os.path.exists("/dev/ROUT"):
            break
        time.sleep(0.1)
    os.rename("/dev/ROUT", REAL)
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind("/dev/ROUT")
    srv.listen(64)
    log.note(event="proxy up")
    n = 0
    while True:
        c, _ = srv.accept()
        n += 1
        r = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        r.connect(REAL)
        log.note(conn=n, event="connected")
        threading.Thread(target=pump, args=(c, r, log, n, "up"), daemon=True).start()
        threading.Thread(target=pump, args=(r, c, log, n, "down"), daemon=True).start()


# --- drive (in the sandbox) --------------------------------------------------


def drive(path, cmds):
    """Send each command to cgiserver, its marker ({"mark": cmd, ...}) in the
    log before the call and its HTTP reply ({"reply": ...}) after it, so the
    frames it causes can be told apart."""
    sys.path.insert(0, str(SANDBOX))
    import fcgi  # sandbox/fcgi.py

    note = Log(path, ({}, {})).note
    steps = json.loads(Path(cmds).read_text())

    def call(cmd, param, action=0, token=None):
        q = f"cmd={cmd}" + (f"&token={token}" if token else "")
        body = json.dumps([{"cmd": cmd, "action": action, "param": param}]).encode()
        head, out = fcgi.request(q, body)
        try:
            return json.loads(out)
        except ValueError:
            return {"raw": out[:200].hex(), "len": len(out), "head": head}

    login = call("Login", {"User": {"userName": "admin", "password": ""}})
    token = login[0]["value"]["Token"]["name"]
    time.sleep(1)
    for s in steps:
        note(mark=s["cmd"], param=s.get("param", {}), action=s.get("action", 0))
        try:
            if s["cmd"] == "Snap":
                head, out = fcgi.request(
                    f"cmd=Snap&channel=0&rs=1&token={token}", b"", "GET"
                )
                note(
                    reply={
                        "head": head,
                        "len": len(out),
                        "jpeg": out[:2] == b"\xff\xd8",
                        "body": out[:300].decode(errors="replace"),
                    }
                )
            elif s["cmd"] == "Upgrade":
                # cgiserver's multipart upload: the Content-Disposition
                # filename carries "<fileName>&<uuid>&<part>&<totalSize>" (see
                # cgiserver cgi_upgrade). fileName must match UpgradePrepare's.
                data = Path(s["file"]).read_bytes()
                name = s.get("name", Path(s["file"]).name)
                boundary = "----reolinkcapture" + uuid.uuid4().hex[:16]
                disposition = (
                    f'form-data; name="upgrade-package"; '
                    f'filename="{name}&{uuid.uuid4().hex}&0&{len(data)}"'
                )
                body = (
                    (
                        f"--{boundary}\r\n"
                        f"Content-Disposition: {disposition}\r\n"
                        "Content-Type: application/octet-stream\r\n\r\n"
                    ).encode()
                    + data
                    + f"\r\n--{boundary}--\r\n".encode()
                )
                head, out = fcgi.request(
                    f"cmd=Upgrade&token={token}",
                    body,
                    "POST",
                    f"multipart/form-data; boundary={boundary}",
                )
                note(
                    reply={
                        "head": head,
                        "len": len(out),
                        "body": out[:400].decode(errors="replace"),
                    }
                )
            else:
                note(
                    reply=call(s["cmd"], s.get("param", {}), s.get("action", 0), token)
                )
        except Exception as e:  # noqa: BLE001 - a hung or failed call: note it, go on
            note(reply={"error": f"{type(e).__name__}: {e}"})
        time.sleep(s.get("wait", 1.0))
    note(mark="end")


# --- dump --------------------------------------------------------------------

QUIET = {5}  # MSG_APP_HB


def fmt(r):
    arrow = "->" if r["dir"] == "up" else "<-"
    name = r.get("name") or r.get("msg")
    who = f"{r.get('from_name') or r['from']}>{r.get('to_name') or r['to']}"
    kind = "ack" if r["ack"] else ("post" if r["flag"] == 0 else f"req{r['flag']}")
    ret = f" ret={r['ret']}" if r["ack"] else ""
    data = r.get("data", r.get("raw", ""))
    return (
        f"  c{r['conn']} {arrow} {name} ({r.get('msg')}) {kind} pid={r['pid']} {who}"
        f" chn={r.get('chn', 0):#x}{ret} len={r.get('plen', 0)}\n     {data}"
    )


def dump(path, only, everything):
    section = None
    for line in Path(path).read_text().splitlines():
        r = json.loads(line)
        if "mark" in r:
            section = r["mark"]
            if not only or section in only:
                print(f"\n=== {section} {json.dumps(r.get('param', {}))}")
            continue
        if only and section not in only:
            continue
        if "reply" in r:
            print("  reply:", json.dumps(r["reply"])[:400])
        elif "dir" in r:
            if r.get("msg") in QUIET and not everything:
                continue
            print(fmt(r))
        elif not only:
            print("  #", r.get("event"), f"c{r.get('conn', '')}")


# --- fieldmap ----------------------------------------------------------------


def with_field(base, path, v):
    out = copy.deepcopy(base)
    cur = out
    keys = path.split(".")
    for k in keys[:-1]:
        cur = cur[int(k)] if isinstance(cur, list) else cur.setdefault(k, {})
    last = keys[-1]
    if isinstance(cur, list):
        cur[int(last)] = v
    else:
        cur[last] = v
    return out


def steps(spec):
    return [
        {
            "cmd": f["cmd"],
            "param": {f["key"]: with_field(f["base"], f["field"], v)},
            "wait": 0.5,
        }
        for f in spec
        for v in f["values"]
    ]


def sets_by_step(path):
    """[{msg: payload bytes}] per step, in capture order."""
    out, cur = [], None
    for line in Path(path).read_text().splitlines():
        r = json.loads(line)
        if "mark" in r:
            cur = {}
            out.append(cur)
        elif (
            cur is not None
            and r.get("dir") == "up"
            and not r["ack"]
            and "data" in r
            and ((r.get("name") or "").endswith("_SET") or r.get("plen", 0) > 4)
        ):
            # *_SET by name, or any request carrying more than a channel
            # (some ids have no name in the table, e.g. AiAlarm's 2432).
            cur[(r["msg"], r.get("name") or str(r["msg"]))] = bytes.fromhex(r["data"])
    return out


def runs(changed):
    """Contiguous byte ranges."""
    rs = []
    for o in sorted(changed):
        if rs and o == rs[-1][1] + 1:
            rs[-1][1] = o
        else:
            rs.append([o, o])
    return rs


def field_map(spec, path):
    caps = sets_by_step(path)
    k = 0
    for f in spec:
        group = caps[k : k + len(f["values"])]
        k += len(f["values"])
        print(f"\n{f['cmd']} {f['field']}")
        msgs = {m for sets in group for m in sets}
        for m in sorted(msgs):
            pays = [sets.get(m) for sets in group]
            have = [p for p in pays if p is not None]
            if len(have) < 2:
                print(f"  {m[1]} ({m[0]}): sent {len(have)} time(s)")
                continue
            n = min(len(p) for p in have)
            changed = {o for o in range(n) if len({p[o] for p in have}) > 1}
            if not changed:
                print(f"  {m[1]} ({m[0]}): {n} B, no change")
                continue
            rs = runs(changed)
            if len(rs) > 4:  # a grid: summarize
                print(
                    f"  {m[1]} ({m[0]}) {n} B: {len(rs)} runs, bytes {rs[0][0]}-{rs[-1][1]},"
                    f" first {rs[0]}, stride {rs[1][0] - rs[0][0]}"
                )
                continue
            for a, b in rs:
                a4 = a - a % 4  # show the aligned word(s) around the change
                b4 = b + (3 - b % 4)
                vals = [
                    int.from_bytes(p[a4 : b4 + 1], "little") if p else None
                    for p in pays
                ]
                print(
                    f"  {m[1]} ({m[0]}) {n} B: bytes {a}-{b} (word {a4}-{b4}): "
                    + ", ".join(f"{v!r}->{x}" for v, x in zip(f["values"], vals))
                )


def fieldmap(spec_path, out, src):
    spec = json.loads(Path(spec_path).read_text())
    if src is None:
        with tempfile.NamedTemporaryFile("w", suffix=".json") as f:
            json.dump(steps(spec), f, indent=1)
            f.flush()
            capture(f.name, out)
        src = out
    field_map(spec, src)


def main():
    p = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__.split("\n\n", 1)[1],
    )
    sub = p.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture")
    c.add_argument("commands")
    c.add_argument("out", nargs="?", default=WORK / "bus-capture.jsonl")
    d = sub.add_parser("dump")
    d.add_argument("capture")
    d.add_argument("only", nargs="*", metavar="command")
    d.add_argument("-a", action="store_true", help="heartbeats too")
    f = sub.add_parser("fieldmap")
    f.add_argument("spec")
    g = f.add_mutually_exclusive_group()
    g.add_argument("--capture", default=WORK / "bus-fields.jsonl")
    g.add_argument("--from", dest="src", help="map an earlier capture")
    sub.add_parser("names")
    x = sub.add_parser("proxy")
    x.add_argument("log")
    x.add_argument("names", nargs="?")
    x = sub.add_parser("drive")
    x.add_argument("log")
    x.add_argument("commands")
    a = p.parse_args()
    if a.cmd == "capture":
        capture(a.commands, a.out)
    elif a.cmd == "dump":
        dump(a.capture, a.only, a.a)
    elif a.cmd == "fieldmap":
        fieldmap(a.spec, a.capture, a.src)
    elif a.cmd == "names":
        names()
    elif a.cmd == "proxy":
        proxy(a.log, a.names)
    else:
        drive(a.log, a.commands)


if __name__ == "__main__":
    main()
