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
- The motor is driven by PWM on the H-bridge input for its direction (the
  other input low) and ramps: it starts at `MIN_DUTY`, reaches full speed over
  `ACCEL_MS` (1 s), and on stop or reversal slows over `DECEL_MS` (0.5 s)
  before cutting off. If the link drops it cuts off at once. The Display's
  direction arrow brightens with the speed. Settings are at the top of
  `BaseDriver/src/main.cpp`, including `PWM_FREQ_HZ` (20 kHz).

## GS-232B control (Bluetooth, BLE and USB)

The Display answers **Yaesu GS-232B** commands, so rotator software and
devices can drive it as if it were a Yaesu controller.

- **Bluetooth Classic (SPP):** pair with **Rover-Rotator**. Newer devices pair
  without a code; older ones that ask for a PIN use `1234`. On a PC, pairing
  creates a COM port: point the rotator software at it, as a "Yaesu GS-232B"
  rotator. The rover radio head's ESP32 module connects the same way.
- **Bluetooth Low Energy:** the same commands over a Nordic UART Service
  serial port named **Rover-Rotator**, for phone apps such as Serial Bluetooth
  Terminal, nRF Connect or Bluefruit Connect. No pairing needed: connect from
  the app. Set `GS232_ON_BLE` to 0 in `Display/src/main.cpp` to turn it off.
- **USB serial:** the same commands on the Display's USB port at 9600 baud.
  Turn off DTR and RTS in the software, or opening the port resets the board.
- A blue dot at the top of the screen shows a connected Bluetooth client.
  While a go-to is running, the target heading is shown mid-screen.

| Command | Does | Reply |
|---|---|---|
| `C` | read azimuth | `AZ=aaa` |
| `C2` | read azimuth and elevation | `AZ=aaa  EL=eee` |
| `B` | read elevation | `EL=eee` |
| `R` / `L` | turn clockwise / counterclockwise until stopped | |
| `A` / `S` | stop azimuth / stop all | |
| `Maaa` | turn to azimuth `aaa` | |
| `Waaa eee` | turn to azimuth (elevation is not driven) | |
| `P36` / `P45` | 360 / 450 degree mode (450 by default) | |
| `O` | the rotator is at its counterclockwise stop now (sets home) | |
| `F` | the rotator is at its clockwise stop now (sets home 450° back) | |
| `U` `D` `E` `X1`–`X4` `O2` `F2` `Z` | accepted, no effect on this rotator | |
| `H` | help text | several lines |

Commands end with CR (LF also works, for terminals). Data replies end with
CR LF; other commands get a CR; unknown commands get `?>`.

Diagnostics (not part of GS-232B, so rotator software never sends them):

| Send | Does |
|---|---|
| `GPSLOG` | Sends this port every GGA sentence from the GPS, plus once a second the altitude, satellites, HDOP and parser error counts |
| `GPSLOG0` | Stops the GPS log |
| `BTOFF` | USB only: turns Bluetooth (Classic and BLE) off until the next reset, to test radio noise |

The display also prints a memory report on USB at boot.

Behaviour to know:
- **Touch always wins.** Touching the screen cancels any GS-232B motion.
- **Stops on its own** when the Bluetooth client disconnects, when the link to
  BaseDriver drops, or when a go-to makes no progress for 8 seconds.
- **Go-to direction and the 450° travel.** The heading is magnetic and the
  vehicle can be parked facing any way, so the stops are not at a fixed
  bearing. Turn the rotator fully counterclockwise and send `O` (or fully
  clockwise and send `F`). From then on the Display counts the rotation from
  that stop, and a go-to takes the shorter way that stays inside the 450°
  travel (`AZ_TRAVEL_DEG`): where a bearing exists twice (the 90° overlap) it
  goes to the nearer one, otherwise it goes the long way round rather than
  through a stop. The screen and `C`/`C2` always show the magnetic heading;
  the position in the travel is only kept internally.
- Until `O` or `F` is sent, a go-to takes the shorter way round. The stop
  position is not kept across a restart or a move of the vehicle: send `O`
  again after either. A go-to that runs into a limit switch stops after
  8 seconds without progress.

### Setting home and checking it (not yet tested on the rotator)

In a terminal on the Bluetooth or USB port:

1. Send `L` and let the rotator run to the CCW limit switch, then `S`.
2. Send `O` (the reply is a bare CR; nothing on the screen changes).
3. Send `M` with a bearing about 10° counterclockwise of where it points now.
   It should turn almost a full turn clockwise (about 350°), not run 10° into
   the stop.
4. Send `M` with a bearing in the overlap (within 90° clockwise of the home
   bearing) from both ends of the travel; it should go to the nearer copy.
5. Send `R` to the CW limit, `S`, then `F`. Then send `M` with a bearing
   about 10° clockwise of where it points: it should turn about 350°
   counterclockwise, not into the CW stop.
- A go-to stops within 2° of the target (`GOTO_TOLERANCE_DEG`).

## Replacing a board

Put the new board's MAC address in `common/peers.h`, then re-flash both boards.
PlatformIO prints the MAC (`MAC: ...`) at the start of every upload.
