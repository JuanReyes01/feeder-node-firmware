# feeder-node-firmware

ESP-IDF firmware for the three devices at a feeder. One repository, three binaries:

- **reader** (device 1) — reads the RFID module over UART, writes every reading to an SD card in the
  format the analysis pipeline ingests, matches reads against a list of target tags, tells the
  release to fire, and talks to the field station. The live build is `[env:trap]`: one ESP32 carrying
  both the RFID reader and the servo (`-DREADER_LOCAL_SERVO -DSTATION_LINK_GATEWAY`, servo signal on
  GPIO26).
- **release** (device 2) — the two-board alternative, and *not* the configuration in the field. It
  holds the arm/fire cycle: a person places the cord and presses its own button to wind the servo and
  hold it against its mechanical stop, and it decides, on its own, whether an incoming FIRE from the
  reader is a real release or has nothing to act on. No reader antenna, no card, no clock, no station
  link, and no tag list — the reader still decides *when* to ask for a release; this board only knows
  *whether it can*. It still builds and is still supported (`[env:release]`,
  `[env:release_selftest]`). It exists because design.md 3.1 split the boards so that a firing servo
  cannot sag anything the reader depends on; `[env:trap]` deliberately accepts that risk as the cost
  of one board doing the whole job.
- **gateway** (device 3) — bridges the station link between ESP-NOW and USB serial, so no trap and no
  reader needs Wi-Fi or an access point at all. No Wi-Fi and no IP: it calls
  `trigger_link_init(GATEWAY_NODE_ID, NULL)` and never associates with anything. Its console is
  deliberately silenced on UART0 in `[env:gateway]`, because the framed station protocol rides that
  same wire; use `[env:gateway_diag]` on the bench, with the station disconnected, to get `ESP_LOGx`
  back.

The permanent path to the station is: trap —ESP-NOW→ gateway —USB serial→ station. This README named
only two devices until 2026-09-27, which is worth recording rather than quietly fixing: with device 3
absent from the document, "gateway" reads as a *Wi-Fi* gateway, and an engineer lost an hour to that.
Anyone flashing `[env:gateway]` and opening a monitor loses more, because the real build prints
nothing at all.

They share the frame format, the configuration store and the radio layer, which is why they live
together. reader↔release and reader↔gateway go over ESP-NOW; gateway↔station is the one wire in the
chain, USB serial.

The reader replaces the Feather M0 that used to do the logging, and **reuses that stack's Adalogger
FeatherWing** — a microSD socket on SPI plus a PCF8523 RTC on I²C, with no microcontroller of its
own, so it wires straight to the ESP32.

That makes the scientific record this firmware's responsibility. A bug here can cost readings that
years of study depend on, which is why the logging phase is gated on agreeing, file for file, with
the Feather it replaces.

## Where the rest of the project is documented

This README covers building and running the firmware. Everything else lives once, in
[cicg-feeder-project](https://github.com/JuanReyes01/cicg-feeder-project):

- [Design](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/design.md) — requirements, architecture and roadmap
- [Node ↔ station protocol](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/protocol/messages.md) — the contract this repository implements and does not change on its own
- [Wiring and pinout](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/hardware/wiring.md) — read this before connecting anything

## Layout

Current state (P0): `src/main.c` is the **reader** app — it listens to the RFID module and prints
every tag. The two-button servo prototype now sits in `apps/release/main.c`, unbuilt, waiting for
P1; its history is intact in git. How one repository produces two binaries is the spike to settle
when P1 needs both at once.

Target state:

```
components/
  rfid_reader/     listens on UART 19200 8E1, validates the Modbus frame's CRC16, yields 7-byte tags
  reading_log/     SD card writes in the ingest CSV format, plus PCF8523 time
  trigger_link/    ESP-NOW between the paired devices: FIRE, FIRED, PING
  station_link/    the station link behind an interface: ESP-NOW in the prototype, LoRa only if the site survey says so
  node_config/     NVS: device id, pairing, target tags and their version, arm state
  trap_servo/      LEDC servo control, today's main.c logic
apps/
  reader/          device 1
  release/         device 2
```

ESP-IDF picks up a `components/` directory automatically. How one repository produces two binaries
under PlatformIO — one project per app sharing `EXTRA_COMPONENT_DIRS`, or one project that selects
its app at build time — is a spike to settle before writing component code, not after.

`trigger_link` and `station_link` are separate on purpose. They share a frame format and nothing
else: one is tuned for milliseconds, the other for delivery over hours.

## Build

```bash
pio run -e esp32dev            # build
pio run -e esp32dev -t upload  # flash over /dev/ttyUSB0
pio device monitor             # 115200 baud
```

`backup/esp32-original-firmware-4mb.bin` is the factory image read off the first dev board before it
was flashed. Keep it.

## Why `rfid_reader` only ever listens

The original logger firmware never writes to the reader — `rfid.cpp` contains no `Serial1.write()`.
It enables the module and reads whatever it emits. So the module pushes a frame on its own whenever
it reads a tag, and no Modbus master is needed here: parse the frame, check the CRC, take the seven
tag bytes.

So the reader needs no commands at all. The only line this firmware drives towards it is the
high-side power switch that restores the original's `RFID_EN` gating.
