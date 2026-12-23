# DataLoadArdupilot (PJ4)

Loads ArduPilot `.BIN` flight logs directly into PlotJuggler 4.x.

## Features

- **No conversion needed:** open `.BIN` files directly — no pre-processing or format conversion required.
- **All fields, correct units:** every numeric field across all message types is automatically available as a plot series, with units and scaling applied. The unit is shown in each field's tooltip in the dataset list.
- **Multi-instance sensor support:** sensors with multiple instances (e.g. two GPS units) are kept separate and clearly labelled.
- **UTC time axis:** when the log contains a valid GPS time, all timestamps are UTC seconds since the Unix epoch;
  otherwise the boot clock (seconds since boot) is used.
- **Plot markers:** log messages (`MSG`), flight modes (`MODE`) and arm/disarm state (`ARM`) are also published as
  markers on the `_markers` topic, which can be overlaid on any plot. See [docs/markers.md](docs/markers.md).
- **Flight mode names:** `MODE` gets a `ModeName` text series (e.g. `LOITER`), with names resolved from the vehicle type
  found in the log.
- **Message and field descriptions:** hover a message (topic) or a field in the dataset list to see what ArduPilot
  says it is. The descriptions are built in for Copter, Plane, Rover and Sub, chosen by the vehicle type found in the
  log, or come from your own file. Needs PlotJuggler with SDK 1.2.0; an older host just shows no tooltips. See
  [docs/log_messages.md](docs/log_messages.md).
- **Info dialog** with four tabs:
  - **Parameters** — all flight parameters from the log, with live search filtering and export of the listed
    parameters to a `.param` file.
  - **Embedded Files** — any files embedded in the log (e.g. crash dumps, config backups), exportable to a folder.
    A file can be logged several times: select it to see its versions and choose the one to export with `<` and
    `>` (the largest is chosen at first). A version with a gap is exported up to the gap. Versions, and
    files, whose start is missing are not listed. File names are validated, and you are asked before existing files are
    overwritten.
  - **Messages** — all flight messages with timestamps.
  - **Loader Settings** — an optional custom mode names file (JSON or MAVLink `ardupilotmega.xml`) for custom
    firmware, and an optional log-message descriptions file (JSON or XML); it also shows which ArduPilot commit the
    descriptions come from. See [docs/settings.md](docs/settings.md).

> The official-naming compatibility option is only available in the PJ3 version.
