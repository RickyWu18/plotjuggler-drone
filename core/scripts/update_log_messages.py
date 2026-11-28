#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Refreshes the built-in ArduPilot log-message metadata in core/data/log_messages/.

usage: update_log_messages.py

Downloads LogMessages.json.xz of the `latest` build of each vehicle from firmware.ardupilot.org (the file is generated
upstream by Tools/autotest/logger_metadata) and stores it unchanged. A download is only kept when it is a valid xz
file holding JSON with `firmware.git_sha` (the same check gen_log_messages.py makes at build time), so a failed run
leaves the previous files in place. Run it by hand and commit the result; the build itself never touches the network.
"""

import json
import lzma
import pathlib
import sys
import urllib.request

VEHICLES = ["Copter", "Plane", "Rover", "Sub"]
URL = "https://firmware.ardupilot.org/{vehicle}/latest/__METADATA__/LogMessages.json.xz"
OUT_DIR = pathlib.Path(__file__).resolve().parent.parent / "data" / "log_messages"


def main() -> None:
    downloads = {}
    for vehicle in VEHICLES:
        with urllib.request.urlopen(URL.format(vehicle=vehicle), timeout=60) as response:
            data = response.read()
        document = json.loads(lzma.decompress(data))
        sha = document.get("firmware", {}).get("git_sha")
        if not sha or not document.get("logformats"):
            raise SystemExit(f"error: {vehicle}: no firmware.git_sha or no logformats")
        downloads[vehicle] = (data, sha)

    OUT_DIR.mkdir(exist_ok=True)
    for vehicle, (data, sha) in downloads.items():
        path = OUT_DIR / f"{vehicle}.json.xz"
        changed = not path.exists() or path.read_bytes() != data
        if changed:
            path.write_bytes(data)
        print(f"{vehicle}: {sha[:8]} ({'updated' if changed else 'unchanged'})")


if __name__ == "__main__":
    sys.exit(main())
