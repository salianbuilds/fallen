# fallen

fallen

## Firmware

The rover firmware lives in [`fallen-firmware/`](fallen-firmware/): an ESP32-S3
PlatformIO project (Arduino-ESP32 2.0.17) that drives the DRV8833 tracks, the
MG90S pan/tilt turret, the OV2640 FPV stream, the VL53L1X radar sweep and the
MPU6050 attitude filter, and serves the whole thing from a single-page dashboard
at `http://<rover-ip>/`.

### Build

Python 3.8+ is all that is needed up front; PlatformIO downloads the toolchain
on the first build.

```bash
pip install platformio          # or: pipx install platformio
cd fallen-firmware
pio run                         # compile + link
```

A clean build should finish with Flash ~891 KB (13.6 % of the 6.5 MB app
partition) and static RAM ~49.7 KB (15.2 %).

### Flash

The board is an ESP32-S3-WROOM-1-N16R8 on native USB CDC, so the port shows up as
`/dev/ttyACM*`, `/dev/cu.usbmodem*` or `COM*`.

```bash
cd fallen-firmware
pio run -t upload               # build and flash
pio device monitor              # 115200 baud, exception decoder enabled
```

If the board does not drop into the ROM loader by itself, hold BOOT (GPIO0)
while tapping reset. Erase first only when the partition layout has changed:

```bash
pio run -t erase && pio run -t upload
```

### First boot

The firmware joins Wi-Fi `fallen-rover` (password `rover12345`); change
`FALLEN_WIFI_SSID` / `FALLEN_WIFI_PASS` in `platformio.ini` for your own
network. If no station is found within 12 s it raises the fallback AP
`Fallen-Rover` (`fallen1234`). Either way, open the IP printed on the serial
console to reach the dashboard.

Build output (`.pio/`) and the `*.log` captures are ignored by git.
