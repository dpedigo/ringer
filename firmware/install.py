#!/usr/bin/env -S uv run --quiet --script
# /// script
# requires-python = ">=3.11"
# dependencies = ["reolink-aio==0.24.0"]
# ///
"""install.py: build a Ringer image and install it on a camera, the first
time and for every update.

    firmware/install.py <camera> <stock.pak> [--ssh <key.pub>] [--config <toml>]

A stock Reolink .pak is first built into an image with image/build.sh (the
options --ssh, --config and --cert go to it), written as <board>.ringer.pak in
the current directory; an image build.sh made already (*.ringer.pak) is
installed as it is, as is any .pak with --as-is (stock firmware, to go back).

A camera that answers SSH runs Ringer: the image goes to the SD card over
SSH and `ringer upgrade` installs it (it is too big for the camera's RAM).
Otherwise the camera runs Reolink's firmware, and the image goes in as its web
UI would send it:

1. Turns on the camera's HTTPS server over Baichuan (TCP 9000): a
   factory-fresh camera has only that port open. SetNetPort (cmd 36), as the
   Reolink app's port settings do.
2. Logs in to the HTTP API and sends the image the way the web UI's firmware
   upgrade page does: UpgradePrepare with the file name, then 38912-byte
   multipart pieces to cmd=Upgrade. The camera's updater checks only the
   name, <board>.<version>.pak, refusing the version it has installed, so the
   image always goes as <board>.ringer.pak (board: GetDevInfo's hardVer).

That name would let any model's image through, so both ways first check that
the .pak's own name starts with the camera's board.

Either way it then waits for the camera to reboot into the image and open
SSH. Without --password it tries admin with none (a fresh camera), then asks.
"""

import argparse
import asyncio
import contextlib
import getpass
import json
import re
import shlex
import socket
import ssl
import subprocess
import sys
import time
import urllib.error
import urllib.request
import uuid
from pathlib import Path

from reolink_aio.api import Host
from reolink_aio.baichuan.util import PortType
from reolink_aio.exceptions import CredentialsInvalidError

PAK_MAGIC = 0x32725913  # pakler.PAK_MAGIC, little-endian in the file
PIECE = 38912  # the web UI's piece size
REBOOT_WAIT = 600  # seconds for the camera to flash, reboot and open SSH
HERE = Path(__file__).resolve().parent
# build.sh's key when none is given, and so the one an image has by default.
DEFAULT_KEY = HERE / "work/qemu/ssh/id_ed25519"
# Where the SD card is mounted on the camera (bridge/src/reolink/sd.rs).
SD = "/mnt/sda"
BOOT_ID = "cat /proc/sys/kernel/random/boot_id"


def fail(msg):
    sys.exit(f"install.py: {msg}")


def run(cmd):
    """Run a command, its output to ours: its exit status."""
    return subprocess.run(cmd, check=False).returncode


async def enable_https(host, port, user, password):
    cam = Host(host, user, password, bc_port=port, bc_only=True)
    try:
        await cam.baichuan.login()
        await cam.baichuan.set_port_enabled(PortType.https, True)
    finally:
        with contextlib.suppress(Exception):
            await cam.logout()


class Api:
    """The camera's HTTP API (cgi-bin/api.cgi), as the web UI uses it."""

    def __init__(self, base):
        self.base = base
        self.token = None
        # The camera's certificate is self-signed.
        self.ctx = ssl._create_unverified_context()

    def post(self, query, body, ctype="application/json"):
        url = f"{self.base}/cgi-bin/api.cgi?{query}"
        if self.token:
            url += f"&token={self.token}"
        req = urllib.request.Request(url, data=body, headers={"Content-Type": ctype})
        with urllib.request.urlopen(req, context=self.ctx, timeout=120) as r:
            out = json.loads(r.read())
        return out[0] if isinstance(out, list) and out else {}

    def cmd(self, name, param):
        body = json.dumps([{"cmd": name, "action": 0, "param": param}]).encode()
        return self.post(f"cmd={name}", body)


def error(reply):
    e = reply.get("error", {})
    return f"{e.get('detail', 'refused')} (rspCode {e.get('rspCode', '?')})"


def wait_port(host, port, up, timeout, banner=b""):
    """Wait until TCP `port` accepts connections and sends `banner` first
    (up), or refuses them (not up)."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            with socket.create_connection((host, port), timeout=3) as s:
                if up and (not banner or s.recv(len(banner)) == banner):
                    return True
        except OSError:
            if not up:
                return True
        time.sleep(3)
    return False


def ssh_up(a, timeout):
    """SSH answers: its banner, not only an open port (a NAT or port forward
    accepts before the server is there)."""
    return wait_port(a.camera, a.ssh_port, True, timeout, b"SSH-")


def build(a):
    """The image built from the stock .pak in a.image, by build.sh."""
    out = Path.cwd() / f"{a.image.name.split('.')[0]}.ringer.pak"
    cmd = [str(HERE / "image/build.sh")]
    for opt in ("ssh", "config", "cert"):
        if getattr(a, opt):
            cmd += [f"--{opt}", str(getattr(a, opt))]
    print(f"Building {out.name} from {a.image.name} ...", flush=True)
    if run([*cmd, str(a.image), str(out)]) != 0:
        fail("building the image failed")
    return out


def check_board(image, board):
    """Stop unless the image's name says it is for this camera's board."""
    if image.name.split(".")[0] != board:
        fail(
            f"{image.name} is not named as an image for this camera "
            f"({board}.<version>.pak); another model's firmware can leave it "
            "unable to boot"
        )


def identity(a):
    """The SSH private key for the camera: --identity, else the one beside
    --ssh's public key, else build.sh's default; None leaves it to ssh."""
    if a.identity:
        return a.identity
    if a.ssh and a.ssh.suffix == ".pub" and a.ssh.with_suffix("").is_file():
        return a.ssh.with_suffix("")
    return DEFAULT_KEY if DEFAULT_KEY.is_file() else None


def update_over_ssh(a, image, pubkey):
    """Copy the image to the SD card and install it with `ringer upgrade`.
    `pubkey` is the key built into the image, if this run built it."""
    key = identity(a)
    # The camera makes its host key at its first boot: trusted on first use.
    opts = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]
    opts += ["-o", "StrictHostKeyChecking=accept-new"]
    # Give up on a camera that is gone for 2 minutes (a reset mid-copy).
    opts += ["-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=8"]
    if key:
        opts += ["-i", str(key)]
    target = f"root@{a.camera}"
    cmd = ["ssh", "-p", str(a.ssh_port), *opts, target]

    def ssh(script, capture=False):
        r = subprocess.run(
            [*cmd, script],
            capture_output=capture,
            text=True,
            check=False,
        )
        if r.returncode == 255:
            fail(
                f"SSH to {target} failed (key: {key or 'ssh default'}; see --identity)"
            )
        return r

    def boot_id():
        """The kernel's boot id, new at every boot; None without SSH."""
        # Not ssh(): during the reboot a failed connection is expected.
        r = subprocess.run([*cmd, BOOT_ID], capture_output=True, text=True, check=False)
        return r.stdout.strip() if r.returncode == 0 else None

    # The first board_type is the <dvr> element's, as the bridge reads it.
    xml = ssh("grep 'board_type=' /mnt/app/dvr.xml", capture=True).stdout
    board = re.search(r'(?<!\S)board_type="([^"]+)"', xml)
    if not board:
        fail("could not read the camera's board from /mnt/app/dvr.xml over SSH")
    check_board(image, board[1])

    if pubkey:
        # An image with another key would lock SSH out after the update.
        keys = ssh("cat /root/.ssh/authorized_keys", capture=True).stdout
        mine = pubkey.read_text().split()[:2]
        if not any(line.split()[:2] == mine for line in keys.splitlines()):
            fail(
                f"the camera doesn't take {pubkey.name}, the key the image was built "
                "with: give the key it does take with --ssh"
            )

    # A card inserted after boot is mounted once its driver loads.
    mounted = f"grep -q ' {SD} ' /proc/mounts"
    r = ssh(
        f"{mounted} || {{ modprobe mmc_na51055 2>/dev/null; i=0; "
        f"while [ $i -lt 15 ] && ! {mounted}; do sleep 1; i=$((i+1)); done; }}; "
        f"{mounted} && mkdir -p {SD}/ringer",
    )
    if r.returncode != 0:
        fail(f"no SD card mounted at {SD} on the camera: the update needs one")
    booted = boot_id() or fail("could not read the camera's boot id over SSH")
    dest = f"{SD}/ringer/{image.name}"
    print(f"Copying {image.name} to the camera's SD card ...", flush=True)
    scp = ["scp", "-O", "-P", str(a.ssh_port), *opts, str(image), f"{target}:{dest}"]
    if run(scp) != 0:
        fail("copying the image failed")
    if ssh(f"/usr/bin/ringer upgrade {shlex.quote(dest)}").returncode != 0:
        fail("the camera refused the update")
    print(
        "Accepted. The camera is installing it and will reboot (a few minutes) ...",
        flush=True,
    )
    # Rebooted once SSH answers with another boot id; a slow or refused
    # connection on the way is no proof.
    end = time.monotonic() + REBOOT_WAIT
    while time.monotonic() < end:
        now = boot_id()
        if now and now != booted:
            return
        time.sleep(5)
    fail(
        f"the camera didn't reboot into the update within {REBOOT_WAIT // 60} "
        "minutes: see /mnt/tmp/ringer/current on it"
    )


def install_stock(a, image):
    """Upload the image through the stock firmware's HTTP API."""
    data = image.read_bytes()
    password = a.password or ""
    print(f"Turning on HTTPS on {a.camera} ...", flush=True)
    # A camera that has just booted may refuse or reset Baichuan for a while.
    asked, end = False, time.monotonic() + 90
    while True:
        try:
            asyncio.run(enable_https(a.camera, a.bc_port, a.user, password))
            break
        except CredentialsInvalidError:
            if asked or a.password is not None or not sys.stdin.isatty():
                fail(f"wrong password for {a.user}")
            password, asked = (
                getpass.getpass(f"{a.user}'s password on {a.camera}: "),
                True,
            )
        except Exception as e:  # noqa: BLE001 - one line for the person running it
            if time.monotonic() > end:
                fail(f"turning on HTTPS: {e}")
            time.sleep(5)
    api = Api(f"https://{a.camera}:{a.https_port}")
    # The web server restarts to take the new port setting: retry until it
    # answers.
    end = time.monotonic() + 90
    while True:
        try:
            login = api.cmd(
                "Login",
                {"User": {"Version": "0", "userName": a.user, "password": password}},
            )
            break
        except (urllib.error.URLError, OSError) as e:
            if time.monotonic() > end:
                fail(f"HTTPS on port {a.https_port} didn't answer: {e}")
            time.sleep(5)
    try:
        if login.get("code") != 0:
            fail(f"login: {error(login)}")
        api.token = login["value"]["Token"]["name"]
        info = api.cmd("GetDevInfo", {})
        dev = info.get("value", {}).get("DevInfo", {})
        board = dev.get("hardVer") or fail(f"GetDevInfo: {error(info)}")
        print(
            f"Camera: {dev.get('model', '?')}, board {board}, firmware {dev.get('firmVer', '?')}"
        )

        check_board(image, board)
        name = f"{board}.ringer.pak"
        prep = api.cmd(
            "UpgradePrepare",
            {
                "restoreCfg": 0,
                "fileName": name,
                "ipcChnBit": "0",
                "fileSize": len(data),
            },
        )
        if prep.get("code") != 0:
            fail(f"the camera refused the update: {error(prep)}")

        folder = str(uuid.uuid4())
        pieces = -(-len(data) // PIECE)
        for i in range(pieces):
            boundary = uuid.uuid4().hex
            head = (
                f"--{boundary}\r\nContent-Disposition: form-data; "
                f'name="upgrade-package"; filename="{name}&{folder}&{i}&{len(data)}"\r\n'
                "Content-Type: application/octet-stream\r\n\r\n"
            )
            body = (
                head.encode()
                + data[i * PIECE : (i + 1) * PIECE]
                + f"\r\n--{boundary}--\r\n".encode()
            )
            r = api.post(
                "cmd=Upgrade&file=upgrade-package&",
                body,
                f"multipart/form-data; boundary={boundary}",
            )
            if r.get("code") != 0:
                print()
                fail(f"piece {i + 1} of {pieces} refused: {error(r)}")
            print(f"\rUploading: {100 * (i + 1) // pieces}%", end="", flush=True)
        print()
    except (urllib.error.URLError, OSError) as e:
        print()
        fail(f"talking to the camera: {e}")

    print(
        "Uploaded. The camera is installing it and will reboot (a few minutes) ...",
        flush=True,
    )
    wait_port(a.camera, a.https_port, False, REBOOT_WAIT)


def main():
    p = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__.split("\n\n", 2)[2],
    )
    p.add_argument("camera", help="the camera's address")
    p.add_argument("image", type=Path, help="stock .pak, or an image build.sh made")
    p.add_argument("--as-is", action="store_true", help="install the .pak unchanged")
    p.add_argument(
        "--ssh", type=Path, help="build.sh --ssh: the public key to log in with"
    )
    p.add_argument("--config", type=Path, help="build.sh --config: ringer.toml")
    p.add_argument("--cert", type=Path, help="build.sh --cert")
    p.add_argument(
        "--identity",
        type=Path,
        help="SSH private key for updates (default: --ssh's, else build.sh's)",
    )
    p.add_argument("--password", help="admin's password (default: none, then ask)")
    p.add_argument("--user", default="admin")
    p.add_argument("--bc-port", type=int, default=9000, help="Baichuan port")
    p.add_argument("--https-port", type=int, default=443)
    p.add_argument("--ssh-port", type=int, default=22)
    a = p.parse_args()

    def check_pak(path):
        try:
            with path.open("rb") as f:
                magic = f.read(4)
        except OSError as e:
            fail(f"reading {path}: {e}")
        if len(magic) < 4 or int.from_bytes(magic, "little") != PAK_MAGIC:
            fail(f"{path} is not a .pak")

    check_pak(a.image)
    image, pubkey = a.image, None
    if not a.as_is and not a.image.name.endswith(".ringer.pak"):
        image = build(a)
        pubkey = a.ssh or DEFAULT_KEY.with_suffix(".pub")
    elif a.ssh or a.config or a.cert:
        fail("--ssh, --config and --cert are for building from a stock .pak")
    check_pak(image)
    ringer = image.name.endswith(".ringer.pak")

    if ssh_up(a, 5):
        print(f"{a.camera} answers SSH: updating Ringer over SSH.", flush=True)
        update_over_ssh(a, image, pubkey)
        done = "Ringer is updated"
    else:
        install_stock(a, image)
        done = "Ringer is running. Adopt the camera in Protect"
    if not ringer:
        # Reolink's firmware opens no SSH, but the Reolink app's port.
        if wait_port(a.camera, a.bc_port, True, REBOOT_WAIT):
            print(f"{a.camera} runs {image.name}.")
        else:
            fail(f"{a.camera} didn't come back after {REBOOT_WAIT // 60} minutes")
    elif ssh_up(a, REBOOT_WAIT):
        print(f"{done}: SSH answers on {a.camera}.")
    else:
        fail(
            f"no SSH on {a.camera} after {REBOOT_WAIT // 60} minutes: check its address "
            "in your router (it may have changed), then README.md, Recovery"
        )


if __name__ == "__main__":
    main()
