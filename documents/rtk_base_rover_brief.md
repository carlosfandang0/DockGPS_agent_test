# RTK Base and Rover - Hardware and Function Brief

Purpose: a self-contained description of a working system, so that a developer (or AI agent) can build the
firmware from scratch and be compared against the existing implementation. It defines the hardware, the pinout,
the toolchain and the required behaviour. It does not describe how the existing code is structured.

## 1. What the system is

Two units run **identical firmware**. One is the **base** (stationary reference, GPS only) and one is the
**rover** (display, compass). The base sends RTK corrections to the rover over ESP-NOW. The rover shows its
position **relative to the base** to centimetre accuracy. Absolute position accuracy does not matter. The
purpose is to measure the vector between two boats, which will later guide an autonomous dinghy to a docking point.

## 2. Hardware

| Item | Base unit | Rover unit |
|------|-----------|------------|
| Controller | ESP32 dev board (ESP32-WROOM-32, PlatformIO board `esp32dev`) | same |
| GNSS | UM980 multi-band RTK receiver module, 2 UART ports used | same |
| Display | none | ILI9341 320x240 SPI TFT |
| Compass | none | GY-BNO055 (Bosch BNO055), I2C |

The same firmware must run correctly with or without the display and with or without the compass, because the
base has neither.

### Pinout (classic ESP32 GPIO numbers)

| Signal | GPIO | Notes |
|--------|------|-------|
| UM980 port A, ESP32 TX to UM980 RX | 17 | UART2. Commands and the ASCII `#BESTNAVA` log. 115200 8N1 |
| UM980 port A, UM980 TX to ESP32 RX | 16 | UART2 |
| UM980 port B, ESP32 TX to UM980 RX | 25 | UART1 remapped. RTCM. 115200 8N1 |
| UM980 port B, UM980 TX to ESP32 RX | 26 | UART1 remapped |
| BNO055 SDA | 32 | I2C |
| BNO055 SCL | 33 | I2C. BNO055 address 0x28 (ADDR tied to GND); also probe 0x29 |
| TFT MISO / MOSI / SCLK | 19 / 23 / 18 | SPI |
| TFT CS / DC / RST | 15 / 2 / 4 | |
| BOOT button | 0 | Active low, internal pull-up. Used after boot, never held during reset |
| Console | USB serial, 115200 | |

Both UM980 ports are different UARTs on the receiver, with TX and RX crossed to the ESP32 and a common ground.

Hardware notes:
- The GY-BNO055 board needs its **PS0 and PS1 solder pads bridged to GND** or it does not respond on I2C.
- The UM980 breakout is powered from the dev board (5 V or 3.3 V according to the breakout board). Logic is 3.3 V.
- The TFT's MISO line is wired, which allows its ID to be read (see section 4.6).

## 3. Toolchain

PlatformIO, Arduino framework. `platformio.ini` essentials:

```
[env:esp32dev]
platform = espressif32@6.12.0
board = esp32dev
framework = arduino
monitor_speed = 115200
monitor_raw = yes
lib_deps =
    bodmer/TFT_eSPI@2.5.43
    adafruit/Adafruit GFX Library@^1.11.11
    adafruit/Adafruit BusIO@^1.9.3
    adafruit/Adafruit BNO055@^1.6.3
    Wire
build_flags =
    -DUSER_SETUP_LOADED=1 -DILI9341_DRIVER=1 -DTFT_WIDTH=240 -DTFT_HEIGHT=320
    -DTFT_MISO=19 -DTFT_MOSI=23 -DTFT_SCLK=18 -DTFT_CS=15 -DTFT_DC=2 -DTFT_RST=4
    -DLOAD_GLCD=1 -DLOAD_FONT2=1 -DLOAD_FONT4=1 -DLOAD_FONT6=1 -DLOAD_FONT7=1 -DLOAD_FONT8=1
    -DLOAD_GFXFF=1 -DSMOOTH_FONT=1 -DSPI_FREQUENCY=27000000 -DSPI_READ_FREQUENCY=20000000
```

The TFT_eSPI setup is passed through `build_flags` so that a clean checkout builds without editing library files.
A single `src/main.cpp` is preferred, structured in clearly labelled sections.

## 4. Required function

### 4.1 Role
- Role is **base** or **rover**, stored in non-volatile storage (survives power-off and reboot). Default: rover.
- At each boot, after showing the current role, wait 3 s. If BOOT is pressed in that window, toggle the role,
  save it, and wait for the button to be released. (Holding BOOT during reset enters flash mode, so the button is
  used only after boot.)

### 4.2 UM980 configuration (known-good commands; this subsection may be removed to test research ability)
Sent as text lines on port A unless stated:
- All units: `VERSION`, `config signalgroup 2`, `CONFIG SBAS ENABLE AUTO`.
- Base: `mode base time 60` (60 s survey), then on **port B**: `RTCM1005 1`, `RTCM1074 1`, `RTCM1084 1`,
  `RTCM1094 1`, `RTCM1124 1`, `RTCM1033 10` (the receiver outputs a log on the port that received the command).
- Rover: `mode rover`.
- All units: `bestnava 1` (position log once per second) on port A, after about 3 s.
- Discard any command acknowledgements left on port B after configuration.

### 4.3 GNSS parsing
- Parse the ASCII `#BESTNAVA` log from port A without blocking and without dynamic strings. Lines may be up to
  about 1 kB. **Verify the Unicore CRC32 and reject bad lines.**
- Use only solutions with a valid computed status and a position type other than `NONE`.
- Extract: position type, latitude and longitude (**double precision**), height and undulation, latitude and longitude
  standard deviations, satellites tracked, horizontal speed.
- Accumulate distance travelled (nautical and statute miles) only while speed is at least 0.2 m/s.

### 4.4 RTCM link (ESP-NOW, base to rover)
- Both units use channel 1 and the ESP long-range protocol (`WIFI_PROTOCOL_LR`), because an existing remote control
  system on the same boats uses channel 1 and LR.
- Fixed MAC addresses, set before ESP-NOW starts: base `0C:DC:7E:D0:00:01`, rover `0C:DC:7E:D0:00:02`.
- Base reads RTCM bytes from UM980 port B and sends them **unicast** to the rover, in packets of at most 240 RTCM bytes
  preceded by a 2-byte header (magic `0xD6`, 8-bit sequence number). Send a partial packet after about 8 ms of silence.
  One packet in flight at a time. Count send failures.
- Rover accepts only packets from the base MAC with the correct magic byte. It counts packets, bytes and lost
  packets (sequence gaps), writes the RTCM bytes to UM980 port B, and checks RTCM frames (CRC-24Q).
- Callbacks must not do real work; hand data to the main code.
- The rover discards anything arriving from port B.

### 4.4a Serial buffers
UM980 UART receive buffers are 4096 bytes, enlarged before `begin()`.

### 4.5 Relative position (rover)
- Extract the base's ECEF position from RTCM message 1005 or 1006 (38-bit signed fields, 0.1 mm units).
- Rover ellipsoid height = reported height + geoid undulation (gave a plausible up value of about -5 cm in testing).
- Compute the rover's offset from the base in the base's local east, north and up (metres), the horizontal
  distance, and the true bearing from the rover towards the base.
- The relative position is valid only if the base position is known, a valid fix exists, and RTCM data arrived within
  the last 5 seconds.

### 4.6 Display (optional)
- Detect the display by reading the ILI9341 ID (command `0xD3`; bytes `0x93 0x41` mean present). Print the raw bytes to the console.
  A compile-time override forces it on or off. With no display, the unit runs headless and nothing may hang.
- Refresh about twice a second **without clearing the screen** (overwrite fixed-width rows) to avoid flicker.
- Rows of text, size 2, from x=10: latitude and longitude (8 decimals); role and position type (green when an RTK type);
  satellites and standard deviations; compass heading, pitch and roll (or compass calibration status, or "no compass").
- Rover also shows: RTCM age and lost count (red text "No RTCM from base" before any data), east and north offsets,
  up offset and bearing, and the horizontal distance to the base in large text (3 decimals under 10 m; green when
  position type is `NARROW_INT`, otherwise orange; `-- m` when invalid).
- Base also shows: packets sent and failures, speed, distance travelled, and speed in mph in large text.

### 4.7 Headless status
Once per second print one console line: role, position type, satellites, link counters (base: packets and failures;
rover: packets, bytes, lost, RTCM frames OK and bad), and for the rover the east, north, up, distance and bearing.

### 4.8 Compass (rover; also keep working if absent)
- Probe I2C addresses 0x28 and 0x29 with a short bus timeout. Before starting I2C, recover a stuck bus by clocking SCL 9 times
  and issuing a STOP.
- BNO055 in NDOF mode with its external crystal. Store calibration offsets in non-volatile storage. If stored offsets
  exist at boot, load them first and **then** enable the external crystal; the heading is usable immediately.
  If none exist, show the calibration status (system, gyro, accel, mag, each reaching 3), then save the offsets once fully
  calibrated, re-initialise the chip with them, and use the heading once calibration passes again.
- Holding BOOT for 3 seconds during normal running erases the stored offsets, re-initialises the chip and returns to
  calibration. It must act once per press.
- Read the compass about 20 times per second. Heading is magnetic (no declination correction).

### 4.9 Robustness
- The main loop must not block. All start-up delays are confined to the start-up sequence.
- No dynamic memory growth in the receive paths.
- Drop oversize or corrupt lines without crashing.

## 5. Acceptance criteria

1. Both units build from a clean checkout with the toolchain above.
2. The same binary runs as base on a GPS-only board (no display, no compass) and as rover on the full board.
3. Outdoors with a clear sky, about 5 to 10 m apart: the rover reaches position type `NARROW_INT` and shows the
   distance to the base, matching a tape measure to within a few centimetres.
4. Corrections keep flowing at 1 Hz with essentially no lost packets at close range.
5. Role selection survives power cycling.
6. The rover hides the distance, rather than showing stale data, when RTCM stops for more than 5 seconds.

## 6. Reference result from the existing implementation

Outdoors, units about 1.4 m apart: rover `NARROW_INT`, 31 satellites, standard deviations 0.02 m and 0.01 m,
distance 1.371 m, tape measure agreed to within 3 mm. It also worked up to about 200 m line of sight, with occasional
short gaps in corrections in a busy urban WiFi environment.

