# Rover Rotator

A touch-screen controller for an antenna rotator. Two ESP32 boards talk to each
other over ESP-NOW:

| Project | Board | Job |
|---|---|---|
| `Display/` | WT32-SC01 v3.3 (ESP32, 3.5" 320×480 ST7796 screen, FT6336U touch) | Shows azimuth, elevation, GPS time, date, position and grid locator. Touching the left or right half of the screen turns the rotator. |
| `BaseDriver/` | Adafruit QT Py ESP32-S2 | Reads a WitMotion JY901 angle sensor and switches the motor outputs. |

`common/` holds the files both projects share: the radio packet
(`data_package.h`) and the two boards' MAC addresses (`peers.h`).

## Wiring

**Display (WT32-SC01)**
- GPS module TX → GPIO33 (115200 baud). The GPS is receive-only.
- The screen and touch use the board's built-in wiring. Their settings live in
  `Display/platformio.ini`, so TFT_eSPI's own `User_Setup.h` is not used.

**BaseDriver (QT Py ESP32-S2)**
- JY901 sensor TX → the QT Py's RX pin (Serial1, 19200 baud).
- Motor left (CCW) output: GPIO7. Motor right (CW) output: GPIO6.
- The built-in NeoPixel shows the link: red = no Display, green = linked.

## Building and flashing

Both projects use PlatformIO on platform `espressif32@6.5.0` (Arduino-ESP32
2.0.14). Library versions are pinned in each `platformio.ini`.

**Run PlatformIO from PowerShell, not Git Bash.** The ESP32 tool installer
refuses to run under MSYS/Git Bash. From the repository folder:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -d Display -t upload
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -d BaseDriver -t upload
```

**Flashing the QT Py needs its bootloader.** BaseDriver turns USB serial off
at boot (it stalls Wi-Fi on this single-core chip), so the running firmware
has no COM port. Before uploading:

1. Unplug the QT Py, hold **Boot**, plug it back in, then let go of **Boot**
   (or hold **Boot**, tap **Rst**, release **Boot**).
2. It appears as a new COM port. Upload to it.
3. Press **Rst** afterwards. The S2 cannot leave the bootloader over USB on
   its own, so PlatformIO ends with an error even though the flash succeeded.

## Radio link

- The Display sends every 10 ms; BaseDriver sends every 100 ms.
- Each board accepts only full-size packets from the other board's MAC.
  Another ESP-NOW device nearby will otherwise show up as false link and turn
  state.
- BaseDriver stops the motor 300 ms after the last packet from the Display
  (the Display sends nothing during each ~90 ms screen refresh).
- After the motor stops, it waits 300 ms before it may run the other way.

## Replacing a board

Put the new board's MAC address in `common/peers.h`, then re-flash both boards.
PlatformIO prints the MAC (`MAC: ...`) at the start of every upload.
