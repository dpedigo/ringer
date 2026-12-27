# Working on Ringer

Ringer runs on a Reolink doorbell and makes it a native UniFi Protect camera.
[README.md](README.md) is for people installing it. How Protect and the camera
behave is documented in the module that deals with it: read its module doc
before changing it. [firmware/re/FIRMWARE.md](firmware/re/FIRMWARE.md) holds
what's known about the stock firmware beyond that.

## Rules

- **The camera is small.** One Cortex-A9 core, 75 MB of RAM, ~17 MB of it available
  with everything running. No ffmpeg, no OpenSSL, nothing dynamically linked:
  the bridge is a static musl binary. Bound any buffer that scales with
  picture size.
- **The hot path is counted.** The code that runs for every frame
  (`reolink/streambuf.rs`, `reolink/stream.rs`, `media/xflv.rs`,
  `media/sink.rs`, `media/audio.rs`) sends once per picture, reuses its
  buffers, has no thread per stream and logs nothing per frame.
  Sending costs the most. `bridge/tests/hot_path.rs` checks sends and
  allocations: raise one only on purpose. Measure CPU on the camera: its
  kernel timers tick every 10 ms, so a gain on the host may not be one there.
- **One backend on the camera: the message bus.** Events, settings, talk,
  snapshots and firmware updates go over the bus; video and audio come from
  `device`'s stream buffers. The image has no HTTP API, nginx or RTSP.
- **Log all protocol traffic in full,** both directions, by default: every
  message to and from Protect, the adoption endpoint and the bus. Keep secrets
  out.
- **Removing a stock process** from the image needs both its `start_app` line
  and its binary in `/mnt/app` gone. A binary left in place but not started
  stops `router`'s watchdog feed and resets the camera after ~4 minutes
  (firmware/re/FIRMWARE.md, "Processes").
- **Never regenerate an adopted camera's certificate** (the one the bridge
  made in `/mnt/para/ringer/cert.pem`, or the image's
  `firmware/image/ringer-cert.pem` for a camera adopted with that):
  Protect pins it, and a new one means adopting again.
- **Docs are facts, not a log:** no dates, no "we tried X then Y". A fact
  about Protect or the camera goes in a comment (usually the module doc)
  next to the code that depends on it, saying what was verified where
  (Protect 7.4.114, the bench camera, qemu). Comments carry only what the
  code doesn't say. Firmware findings no code depends on go in
  `firmware/re/FIRMWARE.md`. Usage goes in README.md, working on the project
  here; no per-directory READMEs. Something skipped, unsupported or not yet
  verified on the camera gets a comment starting `Open:` where it would be
  fixed (`git grep 'Open:'` lists them).
- **Git:** work on `main`; don't commit unless asked. Commits end with the
  `Co-Authored-By:` trailer the history uses.

## Layout

Each script's header or `--help` has its full usage.

| Path | What |
|---|---|
| `bridge/src/protect/` | Protect's side: adoption, session, video, events, settings, snapshots, talkback. |
| `bridge/src/camera/` | The interface between Protect's side and a camera. |
| `bridge/src/reolink/` | The camera on the message bus; `device.rs` ties it together. |
| `bridge/src/generic.rs` | The test-pattern camera. |
| `bridge/src/media/` | Video and audio to Protect: extended FLV, H.265 framing, AAC to Opus. |
| `bridge/tests/common/` | The fake Protect and the emulator helpers. |
| `firmware/image/build.sh` | Builds the camera image, bridge included. |
| `firmware/install.py` | Installs an image on a stock or a Ringer camera. |
| `firmware/qemu/` | Boots an image on an emulated camera. |
| `firmware/container.sh` | Runs a command in a container, making it first; the other scripts run themselves with it. |
| `firmware/sandbox/` | Runs the stock `router`, `rpctool` and `cgiserver.cgi` under qemu-user. |
| `firmware/re/` | Reverse engineering tools; `probe/` collects facts from a running camera. |
| `firmware/fw/`, `firmware/work/` | Stock `.pak` files and generated files; gitignored. |

## Build and check

```sh
cd bridge
cargo build --release                                      # test pattern; needs ffmpeg to run
cross build --release --target armv7-unknown-linux-musleabihf   # camera; image/build.sh does it too
```

Before handing work back, these must pass (Claude Code's stop hook,
`.claude/hooks/stop.sh`, runs them, but not `cargo test`):

```sh
cargo fmt --manifest-path bridge/Cargo.toml
cargo clippy --manifest-path bridge/Cargo.toml --all-targets -- -D warnings
uvx ruff@0.17.7 format <python files> && uvx ruff@0.17.7 check <python files>
uvx --from shellcheck-py@0.11.0.1 shellcheck <shell scripts>
python3 -m unittest discover -s firmware/re/probe -p 'test_*.py'
```

## Tests

`cargo test` in `bridge/` runs the unit and integration tests.

**Tests whose tools are missing print `skipped: ...` and pass**, so a green run
can mean nothing ran: with `RINGER_TEST_STRICT=1` they fail instead. The
sandbox tests need podman or docker and a stock `.pak` in `firmware/fw/` (or
`REOLINK_PAK`); the test pattern's need ffmpeg.

The end-to-end tests build an image and boot it in the emulated camera; they
fail, not skip, when they can't run. Run the one that covers your change:

```sh
cd bridge
cargo test --test emulated -- --ignored --nocapture         # ~4 minutes a test
cargo test --test emulated_scene -- --ignored --nocapture --skip stock_firmware   # AI detection
cargo test --test emulated_scene -- --ignored --nocapture stock_firmware   # only for a new stock .pak
cargo test --test emulated_sd -- --ignored --nocapture      # SD recovery, updates; ~10 minutes a test
REOLINK_EMU_SOAK_SECS=1200 cargo test --test emulated soak_in_the_emulated_camera -- --ignored --nocapture
```

A failed one keeps its flash and logs in `$TMPDIR/rp-emu-*`;
`REOLINK_EMU_KEEP=1` always does.

## Run the test pattern against a real Protect

```sh
cd bridge
cp ringer.example.toml ringer.toml   # set a made-up MAC
sudo setcap cap_net_bind_service=+ep target/release/ringer   # after every build
sudo firewall-cmd --add-port=443/tcp       # and UDP 10001 for discovery
./target/release/ringer --config ringer.toml
```

Protect always sends the adoption request to port 443. Without it, adopt with
a token (README.md, "Adopting with a token"). Each camera on one host needs
its own MAC and `talkback_port`.

Test events, with `control_port = 8090` (503: not connected to Protect):

```sh
curl http://127.0.0.1:8090/ring                # g4doorbell only; 409 otherwise
curl http://127.0.0.1:8090/event/person        # or motion, vehicle, animal, package
```

## The emulated camera

`firmware/qemu/boot.sh` boots a `.pak` on qemu-bench's `nt98566` machine, with
the image's own U-Boot, kernel, `device`, `router` and bridge. It runs in a
container (podman or docker), which the first boot builds (several minutes).
Tools the firmware scripts and tests need go in that container
(`firmware/qemu/Containerfile`), not on the host.

```sh
cd firmware
image/build.sh fw/CAM.pak test.pak
qemu/boot.sh --fresh test.pak 120 'ps' 'cat /mnt/tmp/ringer/current'   # run commands after 120 s, then stop
qemu/boot.sh test.pak                           # keeps the settings partitions; Ctrl-C stops
qemu/boot.sh --scene person test.pak 120 'grep msg=8011 /mnt/tmp/ringer/current'
qemu/boot.sh --sd work/qemu/sd.img test.pak     # with an SD card, made if missing
ssh -i work/qemu/ssh/id_ed25519 -p 2222 root@127.0.0.1
```

- The console is logged to `work/qemu/run/console.log`; the bridge logs to
  `/mnt/tmp/ringer/current`.
- `--fresh` is a factory-reset camera: that boot writes `sp` and `para`, so
  `device`, DHCP and SSH only work from the second boot.
- Adopting in a real Protect needs `--net` (`10.0.2.2` is the host's
  127.0.0.1).
- The watchdog resets the camera as on the real one, which is also how a
  firmware update gets installed (`QEMU_WATCHDOG=none` turns it off).
- Emulator-only changes (root shell, SSH key, debug logging) go into the
  emulated flash, never the image.
- Scenes are in `qemu/scenes/`, each one photo and the same photo shifted:
  `device` broadcasts 8011 only for a moving sequence. `emulated_scene.rs`
  checks boxes measured on those exact frames. `dog` needs animal detection on (Protect's setting);
  `package` never reports on this firmware.
- Not modelled, so only the real camera can verify them: audio input, the
  button, the Reolink Chime's radio, Wi-Fi (the network is
  `eth0`), face boxes.

## The real camera

- SSH: `ssh -i <key> root@<camera>`, with the key `build.sh --ssh` embedded
  (default: the key it generates in `firmware/work/qemu/ssh/`). Copy files
  with `scp -O` (dropbear has no SFTP).
- Before flashing anything new, have a NAND backup (`probe.py --backup`) and
  ideally serial access (firmware/re/FIRMWARE.md, "Getting in").
- A config or certificate in `/mnt/para/ringer/` overrides the image's.
- `ringer ai-boxes 60` on the camera (or the emulator) prints the detection
  boxes in the main stream as they change.
- `firmware/re/probe/probe.py root@<camera>` collects facts from the camera in
  one run. Its output holds Wi-Fi settings: keep it private.

## Reverse engineering

```sh
firmware/sandbox/sandbox.sh --prepare                      # unpacks into work/app-x
firmware/re/ghidra.py import firmware/work/app-x/device    # once per binary
firmware/re/ghidra.py device scalar 13001                  # who uses a message id
firmware/re/ghidra.py device decomp 0x56174                # decompile
firmware/re/ghidra.py device strings 'Snap timeout'        # who logs this
```

- `firmware/re/bus.py` records what the stock HTTP API sends on the bus, per
  call; its `fieldmap` finds a setting's offset in the bus struct by changing
  its value. Use it to find the message behind a setting.
- `firmware/pakfs.sh` lists, unpacks and repacks `.pak` files.

## Debugging on the Protect console

- `/srv/ds/logs/ds.log` (device service): grep the camera's MAC; check
  `protocol: secure_transfer` on "Connection ESTABLISHED".
- `/srv/ms/logs/ms.00.log` (media server): stream setup, codecs
  (`AudioStreamCapabilitiesChanged`, `OutNetUBNTStream`), FeedData failures.
- The database, read-only:
  `sudo -u postgres env PGOPTIONS='-c default_transaction_read_only=on' psql -p 5433 -d unifi-protect`.
- Protect's code: `/usr/share/unifi-protect/app/service.js` (12 MB,
  minified): `grep -boF '<string>'`, then `dd` around the offset.
- `ubvexport` exports a recording from Protect's `.ubv` files.
- Not ours: ds "Upstream missed pong window" (ds's own upstream leg, logged
  for real cameras too) and "upstream ping send failure: Sending after
  closing" at session end.
- A muted browser tab looks exactly like broken live audio.
