# GA ArduCopter — Installation & Firmware Flashing Guide

> This guide covers flashing GA ArduCopter firmware onto supported flight-controller
> hardware, accessing the bootloader for recovery, and verifying a successful installation.
> For build instructions see [GA_BUILD_README.md](GA_BUILD_README.md).

---

## 1. Supported Hardware

| Board | MCU | USB Bootloader VID:PID |
|---|---|---|
| **CubeOrange** *(primary)* | STM32H743 | `0x2DAE:0x1016` |
| CubeBlack | STM32F427 | `0x26AC:0x0011` |
| Pixhawk4 | STM32F765 | `0x3162:0x004B` |

> CubeOrange is the primary target; its `.apj` file is deployed to AWS S3 automatically on
> tagged releases. All three boards are built and stored in the Bitbucket Downloads section.

---

## 2. Obtaining the Firmware

| Artifact | Where to find it |
|---|---|
| `.apj` (Mission Planner / uploader) | Bitbucket repository → **Downloads** (zip file per build) |
| `.bin` (bare binary) | Same zip file |
| CubeOrange `.apj` (latest release) | AWS S3 bucket URL — supplied separately by the GA team |

Filename convention inside the zip:

```
arducopter-CubeOrange.apj   / arducopter-CubeOrange.bin
arducopter-CubeBlack.apj    / arducopter-CubeBlack.bin
arducopter-Pixhawk4.apj     / arducopter-Pixhawk4.bin
```

---

## 3. Prerequisites

| Tool | Minimum version | Purpose |
|---|---|---|
| [Mission Planner](https://ardupilot.org/planner/docs/mission-planner-installation.html) | 1.3.80 | Recommended GUI flashing tool |
| [QGroundControl](https://docs.qgroundcontrol.com/master/en/getting_started/download_and_install.html) | 4.x | Alternative GUI |
| Python | 3.8+ | Required for CLI flashing (`uploader.py`) |
| USB cable | USB-A ↔ USB-Micro-B | **Data-capable** — not a charge-only cable |
| `dfu-util` | 0.9+ | Required for DFU / recovery flashing |
| Zadig *(Windows only)* | latest | Install WinUSB driver for DFU device |

---

## 4. Flashing via Mission Planner *(Recommended)*

1. Connect the flight controller to the PC via USB. Allow USB drivers to install
   (first connection only — Windows may take ~30 s).
2. Open Mission Planner. **Do not** connect to the flight controller yet (leave the
   connection dropdown set to `AUTO` or the correct COM port, but do not press **Connect**).
3. Navigate to **Setup** → **Install Firmware**.
4. Click **Load custom firmware** (bottom of the firmware selection pane).
5. Browse to and select the `.apj` file for the target board.
6. Confirm the prompt. Mission Planner reboots the board into its ArduPilot bootloader
   automatically and flashes the firmware (~30–60 s).
7. The board reboots when complete. Verify the version under **Help** → **About**.

---

## 5. Flashing via Command Line (`uploader.py`)

The script `Tools/scripts/uploader.py` is present in this repository and communicates
directly with the ArduPilot USB bootloader.

```bash
# Linux / macOS
python3 Tools/scripts/uploader.py --port /dev/ttyACM0 arducopter-CubeOrange.apj

# Windows (replace COM3 with the actual port)
python Tools/scripts/uploader.py --port COM3 arducopter-CubeOrange.apj
```

**Notes:**
- The script auto-detects the baud rate. The ArduPilot bootloader is active for ~5 s
  after every power-on; connect within that window or power-cycle after running the command.
- If auto-detection fails, add `--baud-bootloader 115200`.
- Use the `.apj` file (not `.bin`) with this tool.

---

## 6. Bootloader Access (DFU / Recovery Mode)

Use these procedures when the flight controller will not respond to normal flashing
(e.g., firmware is corrupted or the ArduPilot bootloader itself needs replacing).

### 6.1 CubeOrange and CubeBlack — Forcing DFU Mode

The ArduPilot bootloader runs automatically for ~5 s on every power-on. For a full
STM32 DFU entry (bypassing the ArduPilot bootloader entirely):

**CubeOrange**
1. Disconnect USB and all power.
2. Hold down the **BOOT** button on the carrier board (or short the `BOOT0` pad to 3.3 V).
3. While holding **BOOT**, connect USB to the PC.
4. Release **BOOT** after ~2 s.
5. The board enumerates as `STM32 BOOTLOADER` (`0x0483:0xDF11`).

**CubeBlack**
1. Same procedure using the FMU `BOOT0` pin or the carrier-board BOOT button.
2. Alternatively, hold the **safety switch** pressed while applying power — on some
   carrier boards this forces DFU on the FMU.

### 6.2 Pixhawk4 — Forcing DFU Mode

1. Locate the **FMU BOOT** button (small button on the board edge, labelled `BOOT`).
2. Disconnect USB and power.
3. Hold **FMU BOOT** and connect USB.
4. Release after ~2 s.
5. Board enumerates as `STM32 BOOTLOADER` (`0x0483:0xDF11`).

### 6.3 Flashing in DFU Mode with `dfu-util`

**Linux / macOS**

```bash
# Confirm the DFU device is visible
dfu-util -l

# Flash firmware .bin to the ArduPilot bootloader start address
# CubeOrange (H7) — code starts at 0x08020000
dfu-util -a 0 -s 0x08020000:leave -D arducopter-CubeOrange.bin

# CubeBlack / Pixhawk4 (F4/F7) — code starts at 0x08010000
dfu-util -a 0 -s 0x08010000:leave -D arducopter-CubeBlack.bin
```

**Windows**

1. Download and run [Zadig](https://zadig.akeo.ie/).
2. Select `STM32 BOOTLOADER` from the device list.
3. Install the **WinUSB** driver (not libusb-win32).
4. Run `dfu-util` from a command prompt using the commands above.

> **Caution:** Flashing to the wrong address offset will produce a non-booting board.
> Double-check the target board before running `dfu-util`.

---

## 7. Updating the Bootloader via MAVLink

When GA ArduCopter is running normally, the bootloader binary bundled in ROMFS can be
written to flash without entering DFU mode, using the MAVLink
`MAV_CMD_FLASH_BOOTLOADER` command (ID 247) with the magic value `290876` in `param5`.

**Mission Planner**
1. Connect to the flight controller.
2. Open **MAVLink Inspector** → **Long Command** (or use the MAVLink console).
3. Send: command `247`, all params `0` except `param5 = 290876`.

**MAVProxy**

```
long FLASH_BOOTLOADER 0 0 0 0 290876
```

The board updates its bootloader and reboots automatically. No DFU cable or physical
button access is required.

---

## 8. Verifying a Successful Flash

| Method | Expected output |
|---|---|
| Mission Planner → **Help** → **About** | `GA ArduCopter V4.1.1 v<N>` |
| MAVProxy `version` command | Prints `THISFIRMWARE` string |
| First DataFlash log message | Contains full firmware version string |
| Mission Planner HUD | Firmware version shown in the status bar on connect |

---

*Maintained by General Aeronautics Pvt. Ltd. — for issues contact the avionics team.*
