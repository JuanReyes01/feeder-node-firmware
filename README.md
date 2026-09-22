# feeder-node-firmware

ESP-IDF firmware for the feeder nodes of the CICG feeder project. One repository, two binaries:

- **reader** — a feeder that identifies PIT-tagged animals and logs them.
- **trap** — everything the reader does, plus a target-tag list and a servo it fires when a target
  is read.

A trap is a reader with a servo, so the RFID parser, the radio layer and the configuration store are
written once and shared. Keeping them in one repository is what stops the two nodes from drifting
apart on a link that has to stay in lockstep.

## Where the rest of the project is documented

This README covers building and running the firmware. Everything else lives once, in
[cicg-feeder-project](https://github.com/JuanReyes01/cicg-feeder-project):

- [Requirements](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/requirements/trap-network-requirements.md)
- [Architecture](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/architecture/overview.md)
- [Node ↔ station protocol](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/protocol/messages.md) — the contract this repository implements and does not change on its own
- [Wiring and pinout](https://github.com/JuanReyes01/cicg-feeder-project/blob/main/docs/hardware/wiring.md) — read this before connecting anything

## Layout

Current state: a single PlatformIO/ESP-IDF app in `src/main.c` that arms and fires the servo from
two buttons. Target state:

```
components/
  rfid_reader/     UART 19200 8E1, Modbus RTU framing, CRC16, 7-byte tags
  node_link/       the radio behind an interface: ESP-NOW now, LoRa later
  node_config/     NVS: node id, target tags and their version, arm state
  trap_servo/      LEDC servo control, today's main.c logic
apps/
  reader/          reader entry point
  trap/            trap entry point
```

The first task is wiring that layout into the build. ESP-IDF picks up a `components/` directory
automatically; what still has to be decided is how one repository produces two binaries under
PlatformIO — one project per app with a shared `EXTRA_COMPONENT_DIRS`, or one project that selects
its app at build time. Settle it with a spike before writing component code, not after.

## Build

```bash
pio run -e esp32dev            # build
pio run -e esp32dev -t upload  # flash over /dev/ttyUSB0
pio device monitor             # 115200 baud
```

`backup/esp32-original-firmware-4mb.bin` is the factory image read off the first dev board before it
was flashed. Keep it.
