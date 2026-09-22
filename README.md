# feeder-node-firmware

ESP-IDF firmware for the trap node of the CICG feeder project.

The trap node is a single ESP32 that does everything at the feeder: it reads the RFID module over
UART, writes every reading to an SD card in the format the analysis pipeline ingests, matches reads
against a list of target tags, fires the servo and talks to the field station over the radio.

It replaces the Feather M0 that used to do the logging half, and **reuses that stack's Adalogger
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

Current state: a single PlatformIO/ESP-IDF app in `src/main.c` that arms and fires the servo from
two buttons. Target state, one binary:

```
components/
  rfid_reader/     listens on UART 19200 8E1, validates the Modbus frame's CRC16, yields 7-byte tags
  reading_log/     SD card writes in the ingest CSV format, plus PCF8523 time
  node_link/       the radio behind an interface: ESP-NOW now, LoRa later
  node_config/     NVS: node id, target tags and their version, arm state
  trap_servo/      LEDC servo control, today's main.c logic
src/
  main.c           wiring the components together
```

ESP-IDF picks up a `components/` directory automatically, so no build gymnastics are needed.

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
