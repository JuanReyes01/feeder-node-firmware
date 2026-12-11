# feeder-node-firmware

ESP-IDF firmware for the CICG feeder network: the traps and the gateway that connects them to the
field station.

- **trap** (`apps/reader`, built as `[env:trap_pcb]`) — one ESP32 on the "CICG Feeder Trap v0.1"
  PCB. Reads the RFID module over UART, writes every reading to an SD card in the format the analysis
  pipeline ingests, keeps a list of interest (up to 832 tags, sent by the station), and when a tag on
  that list passes while the trap is armed and capturing, releases the latch on its own servo and
  reports the capture. The same firmware runs with or without the latch mounted ("solo lector").
  Each trap takes its id from its own MAC, so nothing is assigned per board.
- **gateway** (`apps/gateway`, `[env:gateway]`) — bridges the station link between ESP-NOW and USB
  serial, so no trap needs Wi-Fi or an access point at all. No Wi-Fi and no IP: it calls
  `trigger_link_init(GATEWAY_NODE_ID, NULL)` and never associates with anything. Its console is
  silenced on UART0 because the framed station protocol rides that same wire; use
  `[env:gateway_diag]` on the bench, with the station disconnected, to get `ESP_LOGx` back.

The path to the station is: trap —ESP-NOW→ gateway —USB serial→ station, or, for a trap out of the
gateway's reach, trap —ESP-NOW→ trap (relay, one hop at most) —ESP-NOW→ gateway.

Three bench tools share the same repository: `[env:calibrate]` (latch calibration over the USB
console; the station can also calibrate a trap over the radio), `[env:featherwing_check]` (the
Adalogger FeatherWing's RTC and SD) and `[env:bench_check]` (reader, servo, RTC and SD of a trap PCB
in one flash, used by `tools/banco.sh`).

The trap replaces the Feather M0 that used to do the logging and **reuses that stack's Adalogger
FeatherWing** — a microSD socket on SPI plus a PCF8523 RTC on I²C, with no microcontroller of its
own, so it wires straight to the ESP32. That makes the scientific record this firmware's
responsibility: a bug here can cost readings that years of study depend on.

Until December 2026 this repository also built a two-board trap: a reader that asked a separate
release board (device 2, `apps/release`) to fire over ESP-NOW. That board is gone from the field and
from the code; `docs/design.md` 3.1 keeps the reasoning behind the split and behind dropping it.

## Where the rest of the project is documented

This README covers building and releasing the firmware. Everything else lives once, in
[cicg-feeder-project](https://github.com/JuanReyes01/cicg-feeder-project):

- [Design](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/design.md) — requirements, architecture and roadmap
- [Node ↔ station protocol](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/protocol/messages.md) — the contract this repository implements and does not change on its own
- [Wiring and pinout](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/hardware/wiring.md) — read this before connecting anything

## Layout

One project, several apps. All of them are compiled into every image and `src/main.c` picks the
entry point at build time: `-DAPP_GATEWAY` selects `apps/gateway/main.c`, `-DAPP_CALIBRATE`,
`-DAPP_FEATHERWING_CHECK` and `-DAPP_BENCH_CHECK` the bench tools, and anything else (`-DAPP_READER`)
falls through to `apps/reader/main.c`, the trap. `src/main.c` is only that dispatcher; the trap's
logic is `apps/reader/main.c`. The only difference between boards is a flag in `platformio.ini`.
One project selecting its app at build time was chosen over one PlatformIO project per app sharing
`EXTRA_COMPONENT_DIRS`, which multiplies build configurations for boards that differ by a flag.

The shared logic lives in `components/`, which ESP-IDF picks up automatically. The plain-C ones are
host-tested with `pio test -e native`. Read the directory for the current list rather than trusting a
copy here. The servo path is `servo_pwm` + `trap_cycle` + `local_trap` (+ `trap_calibration`), the
list of interest is `target_list`, capture mode (pause) is `capture_mode`, and the station link is
`station_proto` + `gateway_route` + `cobs` over `trigger_link` (ESP-NOW) and `link_frame`.

Flash layout: `partitions.csv` (2 MB). `nvs` and `phy_init` sit where ESP-IDF's default table put
them, so a board flashed with an older layout keeps its calibration; `nvs_tgt` (64 KB) holds the list
of interest; the app starts at 0x20000.

## Build

```bash
pio run -e trap_pcb -t upload --upload-port /dev/serial/by-id/<trap>      # a trap
pio run -e gateway  -t upload --upload-port /dev/serial/by-id/<gateway>   # the gateway
pio test -e native                                                        # host tests, no board
pio device monitor -e trap_pcb -p /dev/serial/by-id/<trap>                # 115200 baud
tools/banco.sh trap                                                       # bench: flash and check a trap
```

Pass `--upload-port` explicitly, as `platformio.ini`'s own header insists: with two boards plugged in,
auto-detection will happily flash the wrong one. `tools/banco.sh` refuses to put a trap's firmware on
the gateway's port.

`[env:trap]` is the same trap on an ESP32 DevKit (the bench prototype, servo on GPIO26, angles
compiled in); the field runs `[env:trap_pcb]`, whose angles come from calibration.

`backup/esp32-original-firmware-4mb.bin` is the factory image read off the first dev board before it
was flashed. Keep it.

## Releases

Firmware and station are versioned apart. Every `v*` tag runs `.github/workflows/release.yml`: host
tests, a build of `[env:trap_pcb]` and `[env:gateway]` with the PlatformIO platform pinned in
`platformio.ini` (espressif32 7.0.1, ESP-IDF 6.0.1), and a GitHub release carrying
`FirmwareTrampa-<version>.zip` and `FirmwareGateway-<version>.zip`.

```bash
git tag v0.2.0-rc12 && git push origin v0.2.0-rc12
```

A tag with a hyphen makes a pre-release, which only a station that is itself a pre-release offers.

Each .zip holds `manifest.json` and the three images PlatformIO builds — bootloader (0x1000),
partition table (0x8000) and app (0x20000) — each with its SHA-256. The field station finds the
newest one on this repository's releases (which is why the repository is public: the station reads
them without a token) and installs it over USB from its Firmware screen. It refuses a package that
would write over, move or resize any data partition the board already has, copies that memory to a
backup before writing and checks it byte for byte afterwards, so a trap keeps its calibration, its
capture mode and its list across an update.

The app's own header says which board it is for: `CMakeLists.txt` names the project `CICG-trampa`
or `CICG-gateway` from `CICG_KIND`, which each environment passes in `platformio.ini`
(`board_build.cmake_extra_args`). The station reads it before writing and never puts a trap's
firmware on the gateway or the other way round; `tools/empaquetar_firmware.py` refuses an image
whose header does not match its package. Firmware before 0.2.0-rc12 says just `CICG`; the station
tells those boards apart by their NVS (only a trap writes `hello`, `trapstate`, `targets`,
`capture`).

`tools/min_station.txt` is the oldest station version that understands this firmware's messages; a
station older than that does not offer it. Raise it in the same commit that changes the protocol in a
way an older station cannot follow.

To build the packages locally (the same script the workflow runs):

```bash
pio run -e trap_pcb -e gateway
python3 tools/empaquetar_firmware.py --version 0.2.0-rc12   # writes dist/*.zip
```

## Why the RFID reader only ever listens

The original logger firmware never writes to the reader — `rfid.cpp` contains no `Serial1.write()`.
It enables the module and reads whatever it emits. So the module pushes a frame on its own whenever
it reads a tag, and no Modbus master is needed here: parse the frame, check the CRC, take the seven
tag bytes.

So the reader needs no commands at all. The only line this firmware drives towards it is the
high-side power switch that restores the original's `RFID_EN` gating.
