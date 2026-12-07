# Mini Pupper 4 firmware (MPX-Dog)

**The firmware for the Mini Pupper 4's ESP32-S3.** It runs the robot on its own: the 200 Hz
servo loop and gaits, the face on the screen, voice and chat, the Wi-Fi hotspot and the phone
app it serves, Move skills in a WebAssembly sandbox, and reinforcement-learning walk policies at
50 Hz. No Raspberry Pi and no app store needed: open the robot's address in a phone browser.

| | |
|---|---|
| Chip | ESP32-S3 (ESP32-S3-WROOM-1-N16R8: 16 MB flash, 8 MB PSRAM) |
| Robots | Mini Pupper 4 **SKU1** (short body) and **SKU2** (long body) |
| Framework | ESP-IDF **v5.5.4** |
| Phone app | `pwa-claw/` (Svelte), built and embedded into the firmware |

---

## Contents

1. [Quick start: flash a ready-made image](#quick-start-flash-a-ready-made-image)
2. [Quick start: build from source](#quick-start-build-from-source)
3. [First connection](#first-connection)
4. [Updating a robot: what is kept](#updating-a-robot-what-is-kept)
5. [SKU1 and SKU2 builds](#sku1-and-sku2-builds)
6. [Making release images](#making-release-images)
7. [Developing](#developing)
8. [Documentation](#documentation)
9. [Troubleshooting](#troubleshooting)
10. [Related repositories](#related-repositories)

---

## Quick start: flash a ready-made image

No toolchain needed. Download the `.bin` for your robot from the
[Releases](https://github.com/mangdangroboticsclub/mini_pupper_4_mcu/releases) page:

| Your robot | New robot, or a clean start | Update a robot that is already set up |
|---|---|---|
| SKU1 | `mp4-full-reflash-SKU1_<version>.bin` at **0x0** | `mp4-updateflash-SKU1_<version>.bin` at **0x10000** |
| SKU2 | `mp4-full-reflash-SKU2_<version>.bin` at **0x0** | `mp4-updateflash-SKU2_<version>.bin` at **0x10000** |

Connect the robot over USB, then either:

- **Browser (Chrome or Edge):** open <https://espressif.github.io/esptool-js/>, **Connect**,
  replace the address (it starts at `0x1000`, which is wrong for this robot) with the one
  from the table, choose the file, **Program**.
- **Command line:**
  ```bash
  pip install esptool
  python -m esptool --chip esp32s3 -p COM5 -b 460800 write_flash 0x0 mp4-full-reflash-SKU1_<version>.bin
  ```

A `full` image erases Wi-Fi, servo calibration and settings; an `update` keeps them. Step by
step, with troubleshooting: [docs/FLASHING.md](docs/FLASHING.md).

## Quick start: build from source

**You need:** ESP-IDF v5.5.4 ([install](https://docs.espressif.com/projects/esp-idf/en/v5.5.4/esp32s3/get-started/)
or the [dev container](.devcontainer/README.md)), Node.js 20+ for the phone app, and a USB data
cable.

From an ESP-IDF terminal:

```bash
git clone https://github.com/mangdangroboticsclub/mini_pupper_4_mcu.git
cd mini_pupper_4_mcu
cd pwa-claw && npm ci && cd ..          # phone app dependencies, once
idf.py build                            # target esp32s3 comes from sdkconfig.defaults
idf.py -p COM5 flash monitor            # your port; exit the monitor with Ctrl+]
```

The port is `COMx` on Windows (Device Manager → Ports), `/dev/ttyACM0` or `/dev/ttyUSB0` on
Linux, `/dev/cu.usbmodem…` on macOS. The default build is for **SKU1**; for an SKU2 see
[SKU1 and SKU2 builds](#sku1-and-sku2-builds).

> **Robot identity: read this before flashing a bare ESP32-S3 board.** The default build reads
> the robot's identity from eFuse. A Mini Pupper 4 already has one, and nothing is written. On a
> **blank** board the first boot burns a new random ID and key into eFuse, **permanently**. Only
> flash the default build onto a board that is meant to become a robot. Details:
> [docs/ROBOT_IDENTITY_AND_KEYS.md](docs/ROBOT_IDENTITY_AND_KEYS.md).

## First connection

1. Switch the robot on. It stands up, and its screen shows two eyes.
2. On your phone, join the robot's hotspot **`MPX-Dog 01-XXXXXX`** (no password).
3. Open <http://192.168.2.1/>, pick your Wi-Fi and enter its password.
4. The screen shows the robot's IP on your Wi-Fi, for example `192.168.1.50`. Put the phone back
   on that Wi-Fi and open the IP.

The hotspot starts at every boot, so you can always get back in. Driving, skills, chat, voice and
settings: [USER_GUIDE.md](USER_GUIDE.md).

## Updating a robot: what is kept

| Command or image | Writes | Wi-Fi, calibration, settings (NVS) | Skills, uploaded files and RL policy (`/fs`) |
|---|---|---|---|
| `idf.py app-flash` | the app only (fastest) | kept | kept |
| `idf.py flash` | bootloader, partition table, app, models, system files | kept | kept |
| `update` image at 0x10000 | app, models, system files | kept | kept |
| `full` image / `merged.bin` at 0x0 | everything from 0x0 to 0x910000 | **erased** | kept |
| `idf.py erase-flash` | erases the whole chip | **erased** | **erased** |

The robot's identity is in eFuse: no flash or erase can remove it.

## SKU1 and SKU2 builds

The only difference is `CONFIG_APP_POLICY_ROBOT`, the robot that RL policies are checked against
(`idf.py menuconfig` → *MPX Dog App Configuration* → *This robot*). The default is `sku1`. Build
an SKU2 in its own folder, so the two builds never mix:

```powershell
# Windows (PowerShell): copy your sdkconfig once, with the robot changed
New-Item -ItemType Directory -Force build_sku2 | Out-Null
(Get-Content sdkconfig) -replace 'CONFIG_APP_POLICY_ROBOT="sku1"','CONFIG_APP_POLICY_ROBOT="sku2"' | Set-Content build_sku2\sdkconfig
idf.py -B build_sku2 -D SDKCONFIG="$PWD\build_sku2\sdkconfig" build
```

```bash
# Linux / macOS
mkdir -p build_sku2
sed 's/^CONFIG_APP_POLICY_ROBOT="sku1"/CONFIG_APP_POLICY_ROBOT="sku2"/' sdkconfig > build_sku2/sdkconfig
idf.py -B build_sku2 -D SDKCONFIG="$PWD/build_sku2/sdkconfig" build
```

Run `idf.py build` once first if you have no `sdkconfig` yet. The built-in walkers are
`sku1v2_recovery` for SKU1 and `sku2_recovery` for SKU2 (`main/rl/policies/`).

## Making release images

```bash
idf.py build merge-bin -o merged.bin
python tools/make_release.py build sku1          # → dist/MPX-Dog_SKU1_{full,update}_<date>.bin

idf.py -B build_sku2 -D SDKCONFIG="$PWD/build_sku2/sdkconfig" build merge-bin -o merged.bin
python tools/make_release.py build_sku2 sku2     # → dist/MPX-Dog_SKU2_{full,update}_<date>.bin
```

The script prints each file's size and SHA-256 for the release notes. Attach the four files to a
GitHub Release, with a link to [docs/FLASHING.md](docs/FLASHING.md).

## Developing

| Folder | What it holds |
|---|---|
| `main/robot/` | servo loop, gaits, moves, IMU, battery |
| `main/network/` | HTTP API (`/v1/...`), Wi-Fi hotspot and station, chat WebSocket, the store proxy |
| `main/rl/` | the RL policy runner and the built-in policies (`policies/*.mpxp`) |
| `main/wasm/`, `main/sdk/` | the Move skill sandbox and its host functions |
| `main/agent/`, `main/voice/`, `main/audio/` | the on-device agent, voice and audio |
| `main/display/` | the face, emotions and GIFs |
| `main/lua/`, `main/skills/`, `main/fs/` | Lua scripting, the agent's built-in skills (`SKILL.md`), the `/fs` file system |
| `main/pi/` | the Raspberry Pi (ROS 2) link |
| `components/mpx_identity/` | robot identity, eFuse, enrolment |
| `pwa-claw/` | the phone app (Svelte + Vite) |
| `agent_fs/system/` | read-only files the agent finds at boot (the `system` partition) |
| `tools/` | provisioning, the Pi bridge, host tests, release images |

**Phone app.** Built automatically by `idf.py build` when its sources change
(`MPX_FORCE_PWA=1` forces it, `MPX_SKIP_PWA=1` or `-DMPX_BUILD_PWA=OFF` skips npm). For fast UI
work, run it on your computer against a real robot:

```bash
cd pwa-claw
ROBOT_HOST=192.168.1.50 npm run dev      # PowerShell: $env:ROBOT_HOST="192.168.1.50"; npm run dev
npm test
```

**Reading the robot's state (read-only).** Nothing here moves the robot:

| Endpoint | Returns |
|---|---|
| `ws://<robot>/v1/telemetry/stream` | a JSON frame 10 times a second: IMU (accelerometer in g, gyro in deg/s), the 12 measured joint angles, body attitude, power state, battery. Send `{"rate_hz":N}` for 1 to 50 Hz, or 0 to pause. |
| `GET /v1/robot/telemetry` | the same JSON, once |
| `GET /v1/robot/attitude`, `GET /v1/robot/look` | the current target. Moving takes **POST** with the same parameters (`?roll=..&pitch=..&yaw=..&speed_dps=..`, or a JSON body); a GET with parameters answers `405` and moves nothing. |

```bash
curl http://<robot>/v1/robot/telemetry
curl -X POST "http://<robot>/v1/robot/attitude?roll=10&speed_dps=60"   # lean right
curl -X POST "http://<robot>/v1/robot/attitude"                        # level again
```

**Tests.** `idf.py host-test` runs the firmware's host tests (no board needed), and
`npm test` in `pwa-claw/` the app's. CI ([.github/workflows/ci.yml](.github/workflows/ci.yml))
runs both and builds the firmware with ESP-IDF v5.5.4.

**Skills for the robot** (Move skills in C/WAT/TypeScript, RL policies) are built with the `mpx`
CLI from [mini_pupper_4_sdk](https://github.com/mangdangroboticsclub/mini_pupper_4_sdk).

## Documentation

| Guide | Contents |
|---|---|
| [USER_GUIDE.md](USER_GUIDE.md) | using the robot: app, driving, skills, store, chat, voice, settings |
| [docs/FLASHING.md](docs/FLASHING.md) | flashing the release images, from a browser or the command line |
| [docs/RL.md](docs/RL.md) | RL policies on the ESP32: runner, built-in policies, HTTP routes |
| [docs/NEW_BOARD_BRINGUP.md](docs/NEW_BOARD_BRINGUP.md) | bringing up a new board: connectors, directions, calibration |
| [tools/pi/README.md](tools/pi/README.md) | the Raspberry Pi (ROS 2) link |
| [docs/ROBOT_IDENTITY_AND_KEYS.md](docs/ROBOT_IDENTITY_AND_KEYS.md) | identity, keys and provisioning |
| [docs/PILOT_DEVICE_GUIDE.md](docs/PILOT_DEVICE_GUIDE.md) | bench provisioning of pilot units |
| [docs/VOICE_AGENT_INTEGRATION.md](docs/VOICE_AGENT_INTEGRATION.md) | voice and the agent |
| [docs/FILE_MAP.md](docs/FILE_MAP.md) | where each part of the code lives |

## Troubleshooting

| Problem | Fix |
|---|---|
| `Failed to connect` when flashing | close any serial monitor; try another USB cable (some only charge); or hold **BOOT**, press **RESET**, release **BOOT** |
| `npm` not found during `idf.py build` | install Node.js, or build with `-DMPX_BUILD_PWA=OFF` to keep the app already in `pwa-claw/www/` |
| App changes do not appear on the robot | the app is embedded at build time: rebuild and flash; reload the page on the phone |
| Robot not on your Wi-Fi | join its hotspot and open <http://192.168.2.1/> |
| The hotspot asks for a password nobody knows | hold the **WAKE button (SW3)** while switching the robot on, for 3 s: the hotspot goes back to its open default (calibration, Wi-Fi and skills stay) |
| Boot log: `Short write to '/fs/...'` / `PWA asset deployment failed` | storage full or damaged: the app is still served from the firmware. The log line says which (`No space left on device` or another error); a [clean install](docs/FLASHING.md#b-clean-install) empties storage |
| RL Walk: "trained for sku1, this robot is sku2" | flash the build for your robot model ([SKU1 and SKU2 builds](#sku1-and-sku2-builds)) |
| Chat: "the AI server refused the key" right after joining Wi-Fi | the robot is still activating: try again in a few seconds |

> USB can power the servos from the computer on some cables and ports. If the legs move while
> plugged in with the robot off, unplug and reconnect: back-current can damage a USB port.

## Related repositories

| Repository | What it holds |
|---|---|
| [mini_pupper_4_sdk](https://github.com/mangdangroboticsclub/mini_pupper_4_sdk) | `mpx`: build and upload Move skills and RL policies, publish to the store |
| [mini_pupper_4_rl](https://github.com/mangdangroboticsclub/mini_pupper_4_rl) | training RL policies (walker, get-up) |
| [mini_pupper_4_sim](https://github.com/mangdangroboticsclub/mini_pupper_4_sim) | robot models and simulation |

## License

Apache-2.0. See [LICENSE](LICENSE). Third-party code under `third-party/` keeps its own license.
