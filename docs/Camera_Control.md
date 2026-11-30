# Camera Control (app_cam)

Contract for the optional camera-pointing module. Source: `CM7/App/app_cam.c` (task, commands,
settings) and `CM7/App/cam_proto.c` (protocol core). Host test: `test/host_cam`.

## 1. What it does

The controller **aims** a pan/tilt IP camera on the same LAN at presets stored in the camera:

- on a daily schedule: at each set time it visits a list of presets (the *tour*), stays at each
  one for the *dwell* time, then returns to a *park* preset;
- on command, from the USB console or the cloud: `cam goto 2`.

Every arrival is written to the event journal as `cam at <n> <label>`.

**The pictures do not pass through the controller.** The camera uploads them itself (timed
snapshot to FTP, an NVR, or its vendor cloud). Whatever stores the pictures matches a picture's
time stamp against the `cam at` journal lines to know which view it shows. Set the camera's
snapshot interval shorter than the dwell time so that each view gets at least one picture.

Why the controller does this: the camera sits behind the site router and cannot be reached from
outside. The controller is on the same LAN and already has a command channel to the cloud, so a
camera can be turned from a phone with no port forwarding and no camera-vendor account.

## 2. Build switch

`CM7/App/app_cfg.h`:

```c
#define APP_ENABLE_CAM 1     /* 0 = module not compiled */
```

With `0` (or `-DAPP_ENABLE_CAM=0`) there is no task, no `cam` command, and the SHA-1/MD5
primitives it needs are not built: the image is about 12 KB smaller. With `1` the module idles
until a camera address is set.

Cost with `1`: flash about 12 KB, internal RAM about 4 KB plus a 4 KB task stack, 24 KB of
external SDRAM (reply buffer).

## 3. Protocols

| `cam proto` | Protocol | Authentication | Use for |
|---|---|---|---|
| `onvif` (default) | ONVIF Profile S: SOAP 1.2 over HTTP. `GetCapabilities` and `GetProfiles` once, then `GotoPreset` | WS-Security UsernameToken, password digest (SHA-1) | any brand |
| `isapi` | Hikvision HTTP API: `PUT /ISAPI/PTZCtrl/channels/1/presets/<n>/goto` | HTTP Digest (MD5, qop=auth) | Hikvision models whose ONVIF side handles only one preset |

Notes:

- ONVIF tokens carry the controller's clock. The controller clock must be set (SNTP or RTC) and
  the camera's clock must be roughly right, or the camera refuses the request.
- Plain HTTP only, IPv4 literal address. Both digests keep the password off the wire, but the
  traffic is not encrypted: keep the camera on a trusted LAN.
- ONVIF preset token: the preset number by default. If the camera names its tokens differently,
  give the token as the third argument of `cam preset`.

### Tested cameras

| Camera | Firmware | ONVIF | ISAPI |
|---|---|---|---|
| Hikvision DS-2DE3Q120MY-T/GLSE | V5.7.4 build 220509 | move and snapshot work; **only preset 1 is usable** (a new preset always overwrites token 1, `GotoPreset` to any other token answers OK and does not move) | presets 1..300 work |

Presets are created in the camera (its web page or app), not by the controller.

## 4. Camera account

Give the controller its **own, restricted** camera account. The password is stored in clear
text in the controller's flash file system, so it must not be the administrator's.

- ONVIF: enable ONVIF in the camera and add an ONVIF user of type *operator*.
- ISAPI (Hikvision): add a normal user of level *Operator* and grant it **PTZ control**; a new
  operator has no permissions and gets HTTP 403.

## 5. Commands

`cam ...` on the USB console and as a cloud command (reply in the heartbeat field `cmdr`).

| Command | Meaning |
|---|---|
| `cam` / `cam stat` | settings and state |
| `cam host <ipv4> [port]` | camera address, port default 80 |
| `cam user <name> <password>` | camera account (no spaces, quotes, `< > &` or backslash) |
| `cam proto onvif\|isapi` | protocol |
| `cam preset <1..8> <label> [token]` | label a preset (max 9 characters; `-` clears); optional ONVIF token |
| `cam tour <n> [n ...]` / `cam tour none` | presets visited at each scheduled time, in order |
| `cam sched <HH:MM> [HH:MM ...]` / `cam sched none` | daily times, local, up to 6 |
| `cam dwell <5..3600>` | seconds at each tour preset (default 180) |
| `cam park <0..8>` | preset to return to after a tour; 0 = stay at the last one |
| `cam tz <minutes>` | local time = UTC + minutes (default 720); no daylight-saving rule |
| `cam on` / `cam off` | schedule on / off (manual commands work either way) |
| `cam goto <1..8>` | move now; also ends a tour in progress |
| `cam run` | run the tour now |

`cam goto` and `cam run` only place a request; the move happens within a second or two on the
module's own task. Read the result with `cam` or from the journal.

Example: three views, three times a day.

```
cam host 192.168.1.196
cam user i757 <password>
cam proto isapi
cam preset 1 nft
cam preset 2 coco
cam preset 3 rdwc
cam tour 1 2 3
cam dwell 720
cam sched 9:00 12:00 15:00
cam park 1
cam on
```

## 6. Journal lines

| Type | Text | When |
|---|---|---|
| ACTION | `cam at <n> <label>` | the camera accepted the move to preset n (label `-` if none) |
| FAULT | `cam goto <n> failed: <reason>` | first failure of a streak; a tour stops at the first failure |
| CONFIG | `cam host ...`, `cam tour ...` etc. | a setting changed; the password is never written |

The source column is `auto` for scheduled moves, `cli` or `cloud` for commands. "Accepted"
means the camera answered success; the controller does not measure where the camera points.

## 7. Behaviour details

- A scheduled time is honoured up to 10 minutes late (after a reboot, for example), once per day.
- The module starts 30 s after boot.
- One HTTP exchange times out after 8 s. A failed ONVIF move is retried once after
  rediscovering the camera's services.
- Settings persist in the flash file system as `cam.cfg`.
