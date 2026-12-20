# Message and field descriptions

PlotJuggler shows a tooltip on each topic (message) and field of the dataset list. For a log from this plugin the text
is what ArduPilot says about that message or field, for example `ATT`: "Canonical vehicle attitude", `ATT/Roll`:
"achieved vehicle roll".

## Where the descriptions come from

ArduPilot documents its log messages in comments of the firmware source (`@LoggerMessage`, `@Description`, `@Field`).
The upstream tool `Tools/autotest/logger_metadata` turns them into `LogMessages.json`, `.json.xz` and `.xml`, and the
build server publishes them for every vehicle and version:

    https://firmware.ardupilot.org/<vehicle>/<version>/__METADATA__/LogMessages.json.xz

A log is described by **one source, taken as a whole**: either the file the user chose in the dialog or the built-in
copy of the vehicle. They are never mixed.

1. **The user's file**, when one is chosen in the dialog (`Loader Settings`).
2. **Otherwise the built-in copy** of the vehicle the log reports (see
   [log_vehicle_type.md](../../../../docs/ardupilot/log_vehicle_type.md)): Copter, Plane, Rover or Sub; Heli uses
   Copter's. Tracker, Blimp, AP_Periph and an unknown vehicle have none, so the log gets no descriptions.

A message or field that the chosen source does not know has no description. The vehicle is found by a quick first pass
over the log, so each topic gets its descriptions as soon as it is created, also when the import is stopped.

## The built-in copies

`core/data/log_messages/<Vehicle>.json.xz` are the upstream `latest` files, stored unchanged. They live in the shared
core (`pj_drone::ardupilot::builtinLogMetadata`), so a PJ3 plugin gets the same built-in descriptions. The build turns
them into C++ tables (`core/scripts/gen_log_messages.py`, Python's `lzma`, no network and no extra dependency) and
fails when a file has no `firmware.git_sha`, so every table says which ArduPilot commit it was generated from.

To refresh them, download `LogMessages.json.xz` of each vehicle from the URL above (`<version>` = `latest`), replace
the file of the same vehicle and commit the result. The build checks the new files.

## The commit

The ArduPilot commit (`firmware.git_sha`) the descriptions come from is shown in the **Loader Settings** tab as
"Description built from <first 8 characters>" and stored in full in the dataset metadata of the import as
`log_messages_git_sha`. A user file without a commit shows none.

## File format

The file is JSON or XML; the format is picked from the content (text starting with `<` is XML). Both are the upstream
files as published. Unknown keys and attributes are ignored, and whitespace in a description is collapsed.

```json
{
  "firmware": { "git_sha": "caa5f0d2725b1f1ccffce2c209bc8199f9502a62", "git_branch": "master" },
  "logformats": [
    {
      "name": "ATT",
      "description": "Canonical vehicle attitude",
      "fields": [{ "name": "Roll", "description": "achieved vehicle roll" }]
    }
  ]
}
```

```xml
<loggermessagefile>
  <firmware git_sha="caa5f0d2725b1f1ccffce2c209bc8199f9502a62" git_branch="master"/>
  <logformat name="ATT">
    <description>Canonical vehicle attitude</description>
    <fields>
      <field name="Roll"><description>achieved vehicle roll</description></field>
    </fields>
  </logformat>
</loggermessagefile>
```

| Element | Required | Meaning |
|---|---|---|
| `firmware.git_sha` | no | Shown in the dialog and stored in the dataset metadata. |
| `logformats` / `<logformat>` | yes, not empty | One entry per message, with its `name`. |
| `description` | no | Text of the message or field. |
| `fields` / `<field>` | no | The fields of the message, each with its `name`. |

A file that is not valid, has no message list or no messages, or has a message or field without a name is rejected as a
whole; the dialog shows the reason and the built-in descriptions are used. The `.json.xz` file must be unpacked first.

## Limits

- The host accepts 4 KiB per document; a longer description is cut (at a character boundary) to about 2 KB.
- A host older than SDK 1.2.0 has no field and topic metadata: the log loads as before, without descriptions.
- Descriptions are set on every load; a reload starts without them.
