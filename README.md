# feeder-node-firmware

ESP-IDF firmware for the trap node of the CICG feeder project.

The trap node is an ESP32 added to a feeder that already works. It does **not** read the RFID module
itself and it does **not** log anything: it listens in on the serial line the reader already drives
towards the Feather M0, matches what it hears against a list of target tags, fires the servo and
talks to the field station over the radio.

The Feather keeps logging to its SD card, unmodified and unaware. That separation is deliberate: a
bug here must never be able to cost a reading.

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
  rfid_tap/        listens on UART 19200 8E1, validates the Modbus frame's CRC16, yields 7-byte tags
  node_link/       the radio behind an interface: ESP-NOW now, LoRa later
  node_config/     NVS: node id, target tags and their version, arm state
  trap_servo/      LEDC servo control, today's main.c logic
src/
  main.c           wiring the components together
```

ESP-IDF picks up a `components/` directory automatically, so no build gymnastics are needed. The
firmware never transmits on the reader's UART — see `rfid_tap`'s note below.

## Build

```bash
pio run -e esp32dev            # build
pio run -e esp32dev -t upload  # flash over /dev/ttyUSB0
pio device monitor             # 115200 baud
```

`backup/esp32-original-firmware-4mb.bin` is the factory image read off the first dev board before it
was flashed. Keep it.

## Why `rfid_tap` only ever listens

The original logger firmware never writes to the reader — `rfid.cpp` contains no `Serial1.write()`.
It enables the module and reads whatever it emits. So the module pushes a frame on its own whenever
it reads a tag, and no Modbus master is needed here: parse the frame, check the CRC, take the seven
tag bytes.

It also means this firmware **must not** transmit on that line. The reader belongs to the Feather;
two boards driving one device is how a working logger stops working.
