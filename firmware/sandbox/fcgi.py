#!/usr/bin/env python3
"""Talk to the stock cgiserver.cgi (Reolink HTTP API) over FastCGI, no nginx.

fcgi.py serve <arm-runner>        listen on 127.0.0.1:9527 and run cgiserver.cgi
                                  with that socket as stdin (what spawn-fcgi does)
fcgi.py api '<query>' '<json>'    one POST /cgi-bin/api.cgi?<query>, print the reply
fcgi.py http <port>               serve /cgi-bin/api.cgi (GET and POST) over plain HTTP on
                                  127.0.0.1:<port>, forwarding to cgiserver (what
                                  nginx does on the camera)
"""

import os
import socket
import struct
import sys

ADDR = ("127.0.0.1", 9527)


def serve(runner):
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(ADDR)
    s.listen(16)
    os.dup2(s.fileno(), 0)
    os.execvp(runner, [runner, "/mnt/app/cgiserver.cgi"])


def rec(t, rid, body):
    return struct.pack(">BBHHBx", 1, t, rid, len(body), 0) + body


def recs(t, rid, body):
    # FastCGI record length is a u16; split large bodies (firmware uploads).
    if not body:
        return rec(t, rid, b"")
    return b"".join(
        rec(t, rid, body[i : i + 65535]) for i in range(0, len(body), 65535)
    )


def nv(k, v):
    k, v = k.encode(), v.encode()
    ln = lambda n: bytes([n]) if n < 128 else struct.pack(">I", n | 0x80000000)
    return ln(len(k)) + ln(len(v)) + k + v


def request(query, body=b"", method="POST", content_type="application/json"):
    """One FastCGI request; returns (headers, body) as cgiserver wrote them."""
    params = {
        "REQUEST_METHOD": method,
        "SCRIPT_NAME": "/cgi-bin/api.cgi",
        "REQUEST_URI": "/cgi-bin/api.cgi?" + query,
        "DOCUMENT_URI": "/cgi-bin/api.cgi",
        "QUERY_STRING": query,
        "CONTENT_TYPE": content_type,
        "CONTENT_LENGTH": str(len(body)),
        "SERVER_PROTOCOL": "HTTP/1.1",
        "REMOTE_ADDR": "127.0.0.1",
        "REMOTE_PORT": "40000",
        "SERVER_ADDR": "127.0.0.1",
        "SERVER_PORT": "80",
        "HTTP_HOST": "127.0.0.1",
        "GATEWAY_INTERFACE": "CGI/1.1",
    }
    p = b"".join(nv(k, v) for k, v in params.items())
    c = socket.create_connection(ADDR, timeout=120)
    c.sendall(
        rec(1, 1, struct.pack(">HB5x", 1, 0))
        + recs(4, 1, p)
        + rec(4, 1, b"")
        + recs(5, 1, body)
        + rec(5, 1, b"")
    )
    out = b""
    while True:
        h = c.recv(8, socket.MSG_WAITALL)
        if len(h) < 8:
            break
        _, t, _, n, pad = struct.unpack(">BBHHBx", h)
        d = c.recv(n + pad, socket.MSG_WAITALL)[:n] if n + pad else b""
        if t == 6:
            out += d
        if t == 3:
            break
    head, _, rest = out.partition(b"\r\n\r\n")
    return head.decode(errors="replace"), rest


def api(query, body):
    return request(query, body.encode())[1].decode(errors="replace")


def http(port):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class H(BaseHTTPRequestHandler):
        def do_POST(self):
            self.forward("POST")

        def do_GET(self):
            self.forward("GET")

        def forward(self, method):
            path, _, query = self.path.partition("?")
            body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
            if path != "/cgi-bin/api.cgi":
                self.send_error(404)
                return
            head, out = request(query, body, method)
            ctype = next(
                (
                    l.split(":", 1)[1].strip()
                    for l in head.splitlines()
                    if l.lower().startswith("content-type:")
                ),
                "application/json",
            )
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(out)))
            self.end_headers()
            self.wfile.write(out)

    ThreadingHTTPServer(("127.0.0.1", int(port)), H).serve_forever()


if __name__ == "__main__":
    if sys.argv[1] == "serve":
        serve(sys.argv[2])
    elif sys.argv[1] == "http":
        http(sys.argv[2])
    else:
        print(api(sys.argv[2], sys.argv[3]))
