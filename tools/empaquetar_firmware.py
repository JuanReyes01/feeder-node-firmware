#!/usr/bin/env python3
"""Package a release of the trap and gateway firmware for the station.

    pio run -e trap_pcb -e gateway
    python3 tools/empaquetar_firmware.py --version 0.2.0-rc12

writes dist/FirmwareTrampa-<version>.zip and dist/FirmwareGateway-<version>.zip:
each holds manifest.json plus the three images PlatformIO built (bootloader,
partition table, app) and the flash offset each goes to. The field station
installs them over USB from its Firmware screen
(feeder-field-station, adapters/firmware_update.py), finds them on this
repository's GitHub releases, and refuses any package whose images would
land on a board's data partitions (nvs: latch calibration and capture mode;
nvs_tgt: the list of interest; phy_init). .github/workflows/release.yml runs
this on every v* tag.

--min-station (default: the line in tools/min_station.txt) is the oldest
station version that understands this firmware's messages; a station older
than that does not offer it. Raise it in the same commit that changes
docs/protocol/messages.md in a way an older station cannot follow.

Standard library only, so it runs wherever PlatformIO does.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import struct
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MIN_STATION_FILE = ROOT / "tools" / "min_station.txt"

# The station's names for each kind, the environment that builds it, and the
# release asset it becomes. Every trap is a [env:trap_pcb] board.
PACKAGES = (
    ("trap", "trap_pcb", "FirmwareTrampa"),
    ("gateway", "gateway", "FirmwareGateway"),
)
# What each kind's app says it is in its header (CMakeLists.txt, CICG_KIND
# in platformio.ini); the station checks it against the board and the
# manifest before writing.
PROJECT_NAME = {"trap": "CICG-trampa", "gateway": "CICG-gateway"}
BOOTLOADER_OFFSET = 0x1000
PARTITION_TABLE_OFFSET = 0x8000
PARTITION_TABLE_SIZE = 0xC00
BAUD = 115200  # [env:trap_pcb]'s upload_speed: its USB link drops bytes faster

_ENTRY = struct.Struct("<2sBBII16sI")


class PackageError(Exception):
    pass


def partitions(raw: bytes) -> list[tuple[str, int, int, int, int]]:
    """(name, type, subtype, offset, size) for every entry of an ESP-IDF table."""
    found = []
    for at in range(0, len(raw) - _ENTRY.size + 1, _ENTRY.size):
        magic, ptype, subtype, offset, size, label, _flags = _ENTRY.unpack_from(raw, at)
        if magic != b"\xaa\x50":
            break
        found.append((label.split(b"\0", 1)[0].decode(), ptype, subtype, offset, size))
    if not found:
        raise PackageError("partitions.bin is not a partition table")
    return found


def _app_desc(image: bytes) -> bytes:
    """esp_app_desc_t, 0x20 bytes into an ESP-IDF app image."""
    if len(image) < 0x70 or image[0] != 0xE9:
        raise PackageError("firmware.bin is not an ESP32 app image")
    (magic,) = struct.unpack_from("<I", image, 0x20)
    if magic != 0xABCD5432:
        raise PackageError("firmware.bin has no app description")
    return image[0x20:0x70]


def app_version(image: bytes) -> str:
    """esp_app_desc_t.version."""
    return _app_desc(image)[16:48].split(b"\0", 1)[0].decode("utf-8", "replace")


def app_project(image: bytes) -> str:
    """esp_app_desc_t.project_name: CICG-trampa, CICG-gateway."""
    return _app_desc(image)[48:80].split(b"\0", 1)[0].decode("utf-8", "replace")


def build(build_dir: Path, env: str, kind: str, version: str, min_station: str) -> dict:
    folder = build_dir / env
    try:
        bootloader = (folder / "bootloader.bin").read_bytes()
        table = (folder / "partitions.bin").read_bytes()
        app = (folder / "firmware.bin").read_bytes()
    except FileNotFoundError as exc:
        raise PackageError(f"{exc.filename} missing: run `pio run -e {env}` first") from exc
    layout = partitions(table)
    apps = [p for p in layout if p[1] == 0x00]
    factory = next((p for p in apps if p[0] == "factory"), apps[0] if apps else None)
    if factory is None:
        raise PackageError(f"{env}: the partition table has no app partition")
    images = [
        ("bootloader.bin", BOOTLOADER_OFFSET, bootloader),
        ("partitions.bin", PARTITION_TABLE_OFFSET, table),
        ("firmware.bin", factory[3], app),
    ]
    if len(app) > factory[4]:
        raise PackageError(f"{env}: firmware.bin does not fit its {factory[4]:#x}-byte partition")
    project = app_project(app)
    if project != PROJECT_NAME[kind]:
        raise PackageError(
            f"{env}: firmware.bin calls itself {project!r}, not {PROJECT_NAME[kind]!r}: "
            f"build it again (pio run -e {env}; -t clean first if the build is older "
            "than CICG_KIND in platformio.ini)"
        )
    if BOOTLOADER_OFFSET + len(bootloader) > PARTITION_TABLE_OFFSET:
        raise PackageError(f"{env}: bootloader.bin runs into the partition table")
    if len(table) > PARTITION_TABLE_SIZE:
        raise PackageError(f"{env}: partitions.bin is larger than its sector")
    for name, ptype, _subtype, offset, size in layout:
        if ptype != 0x01:
            continue
        for image_name, at, data in images:
            if at < offset + size and offset < at + len(data):
                raise PackageError(f"{env}: {image_name} would overwrite data partition '{name}'")
    return {
        "format": 1,
        "kind": kind,
        "version": version,
        "min_station": min_station,
        "chip": "ESP32",
        "baud": BAUD,
        "env": env,
        "app_version": app_version(app),
        "partitions": [
            {"name": n, "type": t, "subtype": s, "offset": o, "size": z} for n, t, s, o, z in layout
        ],
        "files": [
            {"name": name, "offset": at, "sha256": hashlib.sha256(data).hexdigest()}
            for name, at, data in images
        ],
        "_images": images,
    }


def write_zip(manifest: dict, target: Path) -> None:
    images = manifest.pop("_images")
    target.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED) as archive:
        archive.writestr("manifest.json", json.dumps(manifest, indent=2) + "\n")
        for name, _offset, data in images:
            archive.writestr(name, data)


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--version", required=True, help="release version, without the v")
    parser.add_argument("--min-station", help="oldest station that understands it")
    parser.add_argument("--build-dir", type=Path, default=ROOT / ".pio" / "build")
    parser.add_argument("--out", type=Path, default=ROOT / "dist")
    args = parser.parse_args(argv)
    version = args.version.removeprefix("v")
    min_station = args.min_station
    if min_station is None:
        min_station = MIN_STATION_FILE.read_text(encoding="utf-8").split("#", 1)[0].strip()
    try:
        # Every package is checked before any is written: half a release is
        # worse than none.
        built = [
            (env, asset, build(args.build_dir, env, kind, version, min_station))
            for kind, env, asset in PACKAGES
        ]
    except PackageError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    for env, asset, manifest in built:
        target = args.out / f"{asset}-{version}.zip"
        app = manifest["app_version"]
        write_zip(manifest, target)
        print(f"{target} ({env}, app {app}, station >= {min_station})")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
