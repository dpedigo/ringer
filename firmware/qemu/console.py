#!/usr/bin/env python3
"""console.py <socket> <log> <seconds> [command...]: log the qemu camera's
serial console to <log>; after <seconds>, run each command in its root shell
(one every few seconds), then wait a little for the output and exit. A
command "@N" waits N seconds instead. <seconds> "-" logs until the console
closes."""

import socket
import sys
import threading
import time

path, log, secs, cmds = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
for _ in range(100):
    try:
        s = socket.socket(socket.AF_UNIX)
        s.connect(path)
        break
    except OSError:
        time.sleep(0.1)
else:
    sys.exit(f"console.py: no console at {path}")
out = open(log, "wb", buffering=0)  # noqa: SIM115 (open for the whole run)


def reader():
    while True:
        d = s.recv(4096)
        if not d:
            return
        out.write(d)


t = threading.Thread(target=reader, daemon=True)
t.start()
if secs == "-":
    t.join()
    sys.exit()
time.sleep(float(secs))
for c in cmds:
    if c.startswith("@"):
        time.sleep(float(c[1:]))
        continue
    s.sendall(b"\n" + c.encode() + b"\n")
    time.sleep(4)
time.sleep(2)
