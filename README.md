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

One project, three apps. All three are compiled into every image and `src/main.c` picks the entry
point at build time: `-DAPP_RELEASE` selects `apps/release/main.c`, `-DAPP_GATEWAY` selects
`apps/gateway/main.c`, and anything else (the `-DAPP_READER` builds) falls through to
`apps/reader/main.c`. `src/CMakeLists.txt` compiles all four sources; the only difference between
boards is a flag in `platformio.ini`.

The live trap configuration is `[env:trap]`: one ESP32 carrying both the RFID reader and the servo
(`-DREADER_LOCAL_SERVO`). The two-board split — a reader board plus a separate release board linked
over ESP-NOW — still exists as code and as `[env:release]` / `[env:release_selftest]`, but it is not
the configuration in the field.

`apps/reader/main.c` is the reader (phases P1 + P2), not `src/main.c` — `src/main.c` is only the
dispatcher. This section claimed the opposite until 2026-09-27, and the pair of claims it made was
worse than merely stale: it sent anyone looking for reader logic to a 27-line file that contains
none, and it called `apps/release/main.c` "unbuilt, waiting for P1" when `src/CMakeLists.txt` had
been compiling it all along, so a reader could reasonably conclude the release and gateway images
could not be produced at all and start restructuring the project to fix a problem that did not exist.

The shared logic lives in `components/`, which ESP-IDF picks up automatically. The plain-C ones are
host-tested with `pio test -e native`. Read the directory for the current list rather than trusting a
copy here — the copy that used to sit in this section named `trap_servo/` and `station_link/`, neither
of which ever existed under those names. The servo path is `servo_pwm` + `trap_cycle` + `local_trap`,
and the station link is `station_proto` + `station_link_state` + `gateway_route` + `cobs`.

How one repository produces several binaries was settled, not left open: one project selecting its
app at build time. The alternative — one PlatformIO project per app sharing `EXTRA_COMPONENT_DIRS` —
was rejected because it multiplies build configurations for boards that differ by a single flag.

`trigger_link` and the station-link components are separate on purpose. They share a frame format and
nothing else: one is tuned for milliseconds, the other for delivery over hours.

## Build

```bash
pio run -e trap    -t upload --upload-port /dev/ttyUSB0   # the single-board trap
pio run -e gateway -t upload --upload-port /dev/ttyUSB1   # the ESP-NOW ↔ USB-serial bridge
pio test -e native                                        # host tests, no board
pio device monitor -e trap                                # 115200 baud
```

Pass `--upload-port` explicitly, as `platformio.ini`'s own header insists: with two boards plugged in,
auto-detection will happily flash the wrong one.

`pio device monitor -e gateway` prints nothing, and that is by design — `[env:gateway]` silences
`ESP_LOGx` on UART0 because the framed station protocol rides that same wire. Use `[env:gateway_diag]`,
with the station disconnected, when you need the log back. `[env:trap]` is exempt from the silencing
and does print.

The bring-up variants — `reader_diag`, `reader_hunt`, `reader_raw`, `gateway_diag` — are documented
where they are defined, one comment per environment in `platformio.ini`. Read them there rather than
trusting a second list here.

Until 2026-09-27 this block said `pio run -e esp32dev`, and that was not a stale command but a
non-existent one: `esp32dev` is the *board* named in `[esp32_base]`, which is deliberately not an
`[env]`, so both lines exited with "Unknown environment names" and nobody following this README could
build or flash anything. The leftover `sdkconfig.esp32dev` from the prototype import (5 Aug) makes the
name look legitimate enough to spend time on, which is why the mistake is recorded here instead of
being quietly swapped out.

`backup/esp32-original-firmware-4mb.bin` is the factory image read off the first dev board before it
was flashed. Keep it.

## Why `rfid_reader` only ever listens

The original logger firmware never writes to the reader — `rfid.cpp` contains no `Serial1.write()`.
It enables the module and reads whatever it emits. So the module pushes a frame on its own whenever
it reads a tag, and no Modbus master is needed here: parse the frame, check the CRC, take the seven
tag bytes.

So the reader needs no commands at all. The only line this firmware drives towards it is the
high-side power switch that restores the original's `RFID_EN` gating.
