# Mini Pupper 4 firmware: flashing guide

Put the robot's firmware on its ESP32-S3 from a web browser, with one `.bin` file from the
[Releases](https://github.com/mangdangroboticsclub/mini_pupper_4_mcu/releases) page. No software
to install. It works the same way for **SKU1** and **SKU2**: only the file name changes.

| | What it does | Use it |
|---|---|---|
| **A. Update** | new firmware; keeps calibration, Wi-Fi, settings and installed skills | normally |
| **B. Clean install** | erases the whole robot, then installs the firmware | on a new robot, or if something is wrong |

## Contents

- [Which file](#which-file)
- [A. Update](#a-update)
- [B. Clean install](#b-clean-install)
- [After a clean install](#after-a-clean-install)
- [Command line (optional)](#command-line-optional)
- [Troubleshooting](#troubleshooting)
- [Checksums](#checksums)

## Which file

| Robot | A. Update, at **0x10000** | B. Clean install, at **0x0** |
|---|---|---|
| **SKU1** (short body) | `mp4-updateflash-SKU1_<version>.bin` | `mp4-full-reflash-SKU1_<version>.bin` |
| **SKU2** (long body) | `mp4-updateflash-SKU2_<version>.bin` | `mp4-full-reflash-SKU2_<version>.bin` |

**You need:** Chrome or Edge on a computer, and a USB **data** cable (some cables only charge).

---

## A. Update

### 1. Open the page and connect

1. Connect the robot to the computer with USB, and switch the robot on.
2. Open <https://espressif.github.io/esptool-js/>.
3. Under **Program**, set **Baudrate** to `460800` and click **Connect**. Leave *Show Debug log*
   and *WebUSB (CH340)* unticked.

![Baudrate 460800, then Connect](images/flashing/1_connect.png)

### 2. Pick the robot's port

The browser lists every serial port on the computer. The robot is **USB Serial (COMxx)**. Ignore
the Bluetooth and headset entries. If it is not in the list, check the cable and that the robot
is on: the entry appears only while the robot is plugged in. Select it, then **Connect**.

![The robot is USB Serial (COMxx)](images/flashing/2_port.png)

The page now shows `Connected to device: ESP32-S3`.

### 3. Address 0x10000, the update file, Program

The address box **starts at `0x1000`**, which is wrong for this robot: change it.

![The address box starts as 0x1000](images/flashing/3b_default_0x1000.png)

1. **Flash Address:** `0x10000`
2. **Choose File:** `mp4-updateflash-SKU1_<version>.bin` (SKU2: `mp4-updateflash-SKU2_<version>.bin`)
3. Leave *Flash Mode*, *Flash Frequency* and *Flash Size* on **keep**.
4. Leave **Erase all** unticked.
5. Click **Program**. Writing takes about 2.5 minutes: do not unplug the robot.

![Update: 0x10000, the update file, Erase all off, Program](images/flashing/3_update.png)

### 4. Done

The update is finished when the log ends with **`Hash of data verified.`** and
**`Hard resetting via RTS pin...`**. The robot restarts by itself with the new firmware, and its
calibration, Wi-Fi and skills are as before. That's all.

![Done: Hash of data verified, Hard resetting via RTS pin](images/flashing/5_done.png)

If the robot does not start properly afterwards, do a [clean install](#b-clean-install).

---

## B. Clean install

Use it for a new robot, or when something is wrong, for example:

- the robot does not start, or the screen stays dark;
- the robot's hotspot does not appear, asks for a password, or the app does not open;
- a flash went to the wrong address (the log said `at 0x1000`);
- an update did not help.

It **erases everything** on the robot: calibration, Wi-Fi, settings, installed skills and
uploaded files. The robot's identity is kept (it is in eFuse and cannot be erased).

1. Steps [1](#1-open-the-page-and-connect) and [2](#2-pick-the-robots-port) as above.
2. **Flash Address:** `0x0`
3. **Choose File:** `mp4-full-reflash-SKU1_<version>.bin` (SKU2: `mp4-full-reflash-SKU2_<version>.bin`)
4. Tick **Erase all**.
5. Click **Program**. Erasing and writing take about 3 minutes.

![Clean install: 0x0, the full file, Erase all on, Program](images/flashing/4_clean_install.png)

It is finished when the log ends with **`Hash of data verified.`** and
**`Hard resetting via RTS pin...`**, as in the update.

## After a clean install

The robot starts like a new one:

1. On your phone, join the robot's hotspot **`MP4-XXXXXX`** (its last 6 characters differ per
   robot). It has **no password**. If the phone asks for one, it remembers an old network with
   that name: **Forget** it, then join again.
2. Open <http://192.168.2.1/>. If the phone warns that there is no internet, choose to stay
   connected.
3. Pick your Wi-Fi and enter its password. The robot's screen then shows its IP on your Wi-Fi.
4. **Calibrate the servos** in the app's Calibration page.
5. Install your skills again, and your RL policy if you had one (`mpx rl upload ...`).

Once it is on Wi-Fi, the robot activates itself with the MangDang cloud (a few seconds). Chat
and voice work after that.

---

## Command line (optional)

The same with Python's `esptool` (`pip install esptool`). Use your port: `COM17` on Windows,
`/dev/ttyACM0` on Linux, `/dev/cu.usbmodem...` on macOS.

```bash
# A. Update
python -m esptool --chip esp32s3 -p COM17 -b 460800 write_flash 0x10000 mp4-updateflash-SKU1_<version>.bin

# B. Clean install
python -m esptool --chip esp32s3 -p COM17 erase_flash
python -m esptool --chip esp32s3 -p COM17 -b 460800 write_flash 0x0 mp4-full-reflash-SKU1_<version>.bin
```

## Troubleshooting

| Problem | Fix |
|---|---|
| The robot is not in the port list | use a data cable, switch the robot on, try another USB port. Close any other program using the port (a serial monitor, another flasher tab). |
| `Failed to connect` | as above; or put the ESP32 in download mode: hold **BOOT**, press and release **RESET**, release **BOOT**, then Connect again |
| Stops halfway / `Timed out` | choose Baudrate `115200` and try again |
| The log says `at 0x1000` (below) | the address was left at the default: do a [clean install](#b-clean-install) |
| The hotspot asks for a password nobody knows | hold the robot's **WAKE button (SW3)** while switching it on, and keep holding for 3 s: the hotspot goes back to its open default. Calibration, Wi-Fi and skills stay. (Firmware after 2026-11-30.) |
| Robot does not start, hotspot missing, or the app does not open | do a [clean install](#b-clean-install) |
| RL Walk: the policy was "trained for sku1/sku2" | you flashed the other robot's file: flash the one for your robot |

![Wrong: at 0x1000](images/flashing/5_done_wrong_0x1000.png)

> On some cables and USB ports the computer can power the servos. If the legs move while
> plugged in with the robot off, unplug and plug in again.

## Checksums

Check that a download is complete with `certutil -hashfile <file> SHA256` (Windows) or
`sha256sum <file>` (Linux, macOS):

Each release on the [Releases](https://github.com/mangdangroboticsclub/mini_pupper_4_mcu/releases)
page lists the SHA-256 of its files.

---

## For maintainers: making these files

```bash
idf.py build merge-bin -o merged.bin
python tools/make_release.py build sku1          # → dist/MPX-Dog_SKU1_{full,update}_<date>.bin

idf.py -B build_sku2 -D SDKCONFIG="$PWD/build_sku2/sdkconfig" build merge-bin -o merged.bin
python tools/make_release.py build_sku2 sku2     # → dist/MPX-Dog_SKU2_{full,update}_<date>.bin
```

Setting up `build_sku2`: [SKU1 and SKU2 builds](../README.md#sku1-and-sku2-builds). The script
prints each file's SHA-256: put them in the release notes, and attach the four files.

