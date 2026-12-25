# Ringer

**Use a Reolink Wi-Fi doorbell as a native UniFi Protect doorbell.**

Ringer is a small program that runs on the doorbell itself and makes it look
to UniFi Protect like a G4 Doorbell. There's no extra box or server to run:
you install it as a firmware update, and Protect finds the doorbell in its
device list.

**Ringer replaces the Reolink app.** The firmware image leaves out all of
Reolink's network services: cloud, push notifications, web UI, RTSP, ONVIF, FTP
and the app's own connection. Once it's installed, the doorbell is in effect a
UniFi camera: you view it and change its settings in Protect, and the Reolink
app can no longer connect to it. Only Reolink's software for running the camera
itself (video, detections, SD card recording) stays.

Ringer is unofficial: it isn't affiliated with or endorsed by Ubiquiti or
Reolink ([Disclaimer](#disclaimer)).

> [!WARNING]
> **Use at your own risk.** Installing Ringer replaces the camera's firmware,
> and a mistake can leave the camera unable to boot. Read
> [Recovery](#recovery) first. It has been tested on exactly one combination:
> a Reolink Video Doorbell WiFi (`DB_566128M5MP_W`), Reolink firmware
> `7106_2609241882`, and UniFi Protect 7.4.114 on a UDM Pro.

## Why

UniFi has no recent Wi-Fi doorbell: the newer models need Ethernet at the front
door, and the older Wi-Fi ones are out of production. Reolink sells a capable
one that runs off existing doorbell wiring, but adding it to Protect over ONVIF
gives only video and basic motion. Ringer passes the doorbell's own detections,
rings and audio to Protect as well.

## What works

- **Video:** live view and recording in all three qualities, with audio
- **Doorbell:** rings, and two-way talk from the web UI and the phone app
- **Reolink Chime:** rings when the button is pressed, and can play its own tunes
  for people, vehicles, animals and motion ([below](#reolink-chime))
- **Detections:** motion, people, vehicles and animals, with motion and smart
  detection zones and their sensitivity
- **Internal Storage:** recording to the camera's microSD card (always, on
  detections or off), downloading those recordings from Protect, and formatting
  or ejecting the card
- **Snapshots:** in Protect and as thumbnails for events
- **Day and night:** automatic or manual infrared
- **Privacy zones:** up to four, rectangles only
- **Camera settings in Protect:** picture (brightness, contrast, saturation,
  sharpness, flip and mirror), frame rate and bitrate, microphone, speaker
  volume, status light, and the name, date and logo shown on the video

## What you need

- A **Reolink Video Doorbell WiFi** (item D340W, hardware `DB_566128M5MP_W`).
  Related wired models may need code changes; battery doorbells can't work.
- A **UniFi Protect** console.
- A Linux computer with podman or docker, and
  [`uv`](https://docs.astral.sh/uv/).
- The doorbell's stock firmware (a `.pak` file), from Reolink's download centre
  or the [AT0myks archive](https://github.com/AT0myks/reolink-fw-archive).
- An SSH key pair, to log in to the camera for updates.
- A microSD card (FAT32) in the doorbell, for updates and recovery.

## Install

1. **Connect the doorbell to your network** by setting up its Wi-Fi in the
   Reolink app; Ringer keeps those settings. To skip the app, plug in Ethernet
   and [set Wi-Fi in the config](#wi-fi). Find the camera's address in your
   router.

2. **Build and install the image:**

   ```sh
   git clone https://github.com/dpedigo/ringer
   cd ringer
   firmware/install.py <camera address> <stock>.pak --ssh ~/.ssh/id_ed25519.pub
   ```

   This builds `DB_566128M5MP_W.ringer.pak` from the stock firmware, uploads it
   and waits for the camera to reboot. The first build takes a few minutes. It
   asks for the camera's `admin` password if you set one. To change any
   settings, add `--config <file>` ([Configuration](#configuration)).

3. **Adopt it.** About 20 seconds after the camera boots, it appears in
   Protect's device list. Click **Adopt**.

If the upload fails, open `https://<camera address>`, log in as `admin`, and
upload the `.ringer.pak` on the firmware upgrade page. Don't rename the file:
the camera checks its name.

## Configuration

Every setting has a default, so you may not need a config. To change something,
copy [`bridge/ringer.example.toml`](bridge/ringer.example.toml), uncomment and
edit the settings you want, and pass the file to `install.py` with `--config`.
It's built into the image, so pass it again with every update.

The most useful settings:

| Setting | What it does |
|---|---|
| `name` | The camera's name in Protect. Default: the camera's own name. |
| `preset` | What Protect sees: `g4doorbell` (default on a doorbell) or `g5pro`, a plain camera with no doorbell button. Changing it means [adopting again](#adopt-again). |
| `wifi_ssid`, `wifi_password` | The Wi-Fi network ([below](#wi-fi)). |
| `stationary_secs` | Seconds before a vehicle that stays put counts as parked and its event ends. Default: 60; 0 means never. |

### Wi-Fi

Set both `wifi_ssid` and `wifi_password` to put the doorbell on Wi-Fi without
the Reolink app, or to change networks. For an open network, leave the password
empty. Without these settings, the camera's Wi-Fi stays as it is.

- **Keep Ethernet plugged in until Wi-Fi works.** With a wrong password and no
  Ethernet, the only way to reach the camera is the [SD card](#recovery).
- **The password ends up in the `.pak`,** so keep that file private. To avoid
  that, put the config on the SD card instead ([Recovery](#recovery)).

### Adopting with a token

Use this when Protect can't reach the camera on port 443. In a browser logged in
to Protect, open
`https://<console>/proxy/protect/api/cameras/manage-payload`. Put its `token`
(valid for about 60 minutes) and the console's address in the config, as `token`
and `host`.

## Reolink Chime

A Reolink Chime that came with the doorbell is already paired: plug it in and it
rings when someone presses the button. It talks to the doorbell by its own
radio, so it doesn't need the network or Protect.

Setting the ring volume to 0 in Protect stops the button from ringing the chime
as well as the doorbell. Any other volume turns both back on; the chime has its
own volume.

Everything else is a command on the doorbell, over
[SSH](#troubleshooting):

```sh
ringer chime list                    # paired chimes, their settings and tunes
ringer chime ring                    # ring it now; --tune picks another tune
ringer chime set --volume 2          # 0 to 4; also --led on|off, --name "Hall"
ringer chime tune button moonlight   # the tune for a press
ringer chime tune person pianokey    # ring for people too; "off" stops it
ringer chime pair                    # then put the chime in pairing mode
ringer chime remove <id>             # the id from "list"
```

`ringer chime tune --help` lists the events and tunes. The doorbell can have up
to five chimes; with more than one, say which with `--id`. The tunes for people,
vehicles, animals and motion are separate from Protect's ring volume.

A doorbell's existing mechanical chime isn't supported.

## Update the bridge

Get the latest version with `git pull`, then run the install command again with
the same `--ssh` and `--config`. To move to a newer Reolink firmware, give it
the new stock `.pak`.

The update goes over SSH to the SD card, so the camera needs a card in it. The
adoption and the camera's settings are kept. Ringer turns off Reolink's
automatic updates so they can't replace it.

If you can't use SSH, install the `.pak` [from the SD card](#recovery).

## Recovery

### You can't reach the camera

If the camera still boots but you've lost access (a wrong Wi-Fi password, a bad
config, a lost SSH key), use the SD card:

1. Put the card in a computer and create the folder `/ringer/recover/` on it.
2. Copy in what you need:

   | File | What happens |
   |---|---|
   | `ringer.toml` | Replaces the image's whole config, until you delete `/mnt/para/ringer/ringer.toml` on the camera |
   | `*.pak` | Installed as a firmware update (one at a time). Keep its name: it must start with the camera's hardware name, `DB_566128M5MP_W.` |
   | `cert.pem` | Replaces the camera's certificate. Use only the one it was adopted with; any other means [adopting again](#adopt-again) |

3. Put the card back and power-cycle the camera.

Files that were used move to `/ringer/done/`, and a rejected `.pak` moves to
`/ringer/failed/`.

For a lost SSH key, build an image with a new one and install it from the card:

```sh
firmware/image/build.sh --ssh <new key>.pub <stock>.pak
```

### Going back to Reolink's firmware

Install the stock `.pak` unchanged, logging in with your SSH private key. The
camera's settings stay.

```sh
firmware/install.py <camera address> <stock>.pak --as-is --identity ~/.ssh/id_ed25519
```

Without SSH, put the stock `.pak` on the SD card as above.

### The camera doesn't boot

The SD card can't help here, because Ringer is what reads it. The only way back
is to open the camera and solder a serial connection to its board
([firmware/re/FIRMWARE.md](firmware/re/FIRMWARE.md), "Getting in").

## Troubleshooting

Log in with the key you installed with: `ssh root@<camera address>`. If you
didn't pass `--ssh`, use `ssh -i firmware/work/qemu/ssh/id_ed25519`.

| File on the camera | What it is |
|---|---|
| `/mnt/tmp/ringer/current` | Ringer's log, lost at reboot (the part before it is in `previous`) |
| `/mnt/tmp/ringer/device/current` | The log of Reolink's camera software |
| `/mnt/para/ringer/recover.log` | What was done with files on the SD card |

### Adopt again

After removing the camera from Protect, or to change `preset`, delete the saved
adoption and reboot the camera. Then adopt it in Protect as before.

```sh
ssh root@<camera address> 'rm /mnt/para/ringer/state.json && reboot'
```

## Working on Ringer

[AGENTS.md](AGENTS.md) covers building, testing and the emulated camera.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT), at your option. Unless you explicitly state
otherwise, any contribution intentionally submitted for inclusion in this
project by you, as defined in the Apache-2.0 license, shall be dual licensed
as above, without any additional terms or conditions.

Code ported from other projects keeps its own licence
([THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)).

## Disclaimer

Ringer is not affiliated with, endorsed by or supported by Ubiquiti
Inc. or Reolink. UniFi and UniFi Protect are trademarks of Ubiquiti Inc.;
Reolink is a trademark of its owner. Installing modified firmware may void
your warranty and can leave the camera unable to boot; you do so at your own
risk. No Reolink firmware is distributed here: the image is built from the
stock update you download yourself.
