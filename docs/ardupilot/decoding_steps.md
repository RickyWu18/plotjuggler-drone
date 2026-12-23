# ArduPilot BIN Log — Decoding Steps

How `pj_drone::ardupilot` (`core/`) decodes a BIN log. The full format reference is
[ardupilot_bin_format.md](ardupilot_bin_format.md).

---

## Overview: Two Walks

Every job is a `walk()` over the log with a list of collectors, so each job reads the file once.

- **`walk()`** (`walk/walk.hpp`) does Steps 1, 2 and 7: it frames packets, keeps the FMT layouts, and hands each row
  to the collectors that want its message. It does not scale, split instances or decide what is data.
- **A `Collector`** (`walk/collector.hpp`) is asked `wants(layout)` once per id, then gets `onRow(row)` for each
  wanted row and `finish(result)` at the end.
- **A `FieldBinding<T>`** (`walk/field_binding.hpp`) finds a field by `"MESSAGE.Field"` and checks its format against
  `T`.

| Job | Entry point | Collectors in the walk |
| --- | --- | --- |
| Prescan | `prescan(log)` | UNIT / MULT / FMTU (Steps 3, 5, 6), vehicle (VER, MSG), GPS time offset (Step 9) |
| Decode | `decode(log, info, options, sink, collectors)` | the topic writer (Steps 4, 5, 6, 9), then the caller's |
| Anything else | `walk(log, collectors)` | the caller's, e.g. parameters or embedded files (Step 8) |

An import needs two walks because UNIT, MULT and FMTU rows can appear after the data rows they describe. The prescan
collects them first, so the decode can scale every row as it reads it. A dialog that only shows information calls
`walk()` once with the collectors it needs.

---

## Step 1: Sync to a Packet

Every packet starts with a 3-byte header:

```
[0xA3] [0x95] [msgid] [payload...]
```

Read bytes until the magic pair `0xA3 0x95`; the next byte is the `msgid`.

---

## Step 2: Build Layouts from FMT Packets

`msgid == 128` is always a **FMT** packet, 89 bytes in total:

```
[0xA3][0x95][0x80] | type(1) | length(1) | name(4) | format(16) | labels(64)
```

| Field    | Size | Description |
|----------|------|-------------|
| `type`   | 1    | The message ID this FMT defines |
| `length` | 1    | Total byte size of that message (header included) |
| `name`   | 4    | Message name, e.g. `"ATT"` |
| `format` | 16   | One character per field, e.g. `"QffB"` (Step 4) |
| `labels` | 64   | Comma-separated field names, e.g. `"TimeUS,Roll,Pitch,Flags"` |

Each FMT becomes a `MessageLayout`: field names, formats and byte offsets.

- **The first valid FMT of an id wins.** A later FMT that defines the id differently is counted in `fmt_conflicts`
  and ignored.
- **A FMT with an unknown format character gives no layout.** Its `length` is not trusted either, so the id's packets
  are skipped like corrupt bytes (Step 7) until a valid FMT for it arrives. Counted in `fmt_errors`.
- **The time field** is a `Q` field labelled `TimeUS`.

---

## Step 3: Collect UNIT, MULT and FMTU (Prescan)

- **UNIT** → `unit[char_id] = label` (e.g. `'m'` → `"m"`)
- **MULT** → `mult[char_id] = multiplier` (e.g. `'F'` → `1e-6`). A built-in table holds the standard ids, so scaling
  works without MULT rows.
- **FMTU** → for one message type, a unit id and a multiplier id per field, positionally aligned with `format`.

An FMTU may come before its message's FMT (it is kept until the FMT arrives) or after the message's data (which is why
this is a separate pass). Several FMTUs for one type are merged: each non-empty character replaces the previous one.

---

## Step 4: Decode Each Packet

For any other `msgid`, look up its layout and read the fields in order. All values are **little-endian** with **no
padding** between fields.

| Char    | Bytes | Type | Implicit scale |
|---------|-------|------|----------------|
| `b`     | 1  | `int8_t`   | |
| `B` `M` | 1  | `uint8_t`  | |
| `h`     | 2  | `int16_t`  | |
| `H`     | 2  | `uint16_t` | |
| `c`     | 2  | `int16_t`  | ×1e-2 |
| `C`     | 2  | `uint16_t` | ×1e-2 |
| `g`     | 2  | IEEE 754 half float | |
| `i`     | 4  | `int32_t`  | |
| `I`     | 4  | `uint32_t` | |
| `e`     | 4  | `int32_t`  | ×1e-4 |
| `E`     | 4  | `uint32_t` | ×1e-4 |
| `L`     | 4  | `int32_t` (lat/lon) | ×1e-7 |
| `f`     | 4  | `float`    | |
| `q`     | 8  | `int64_t`  | |
| `Q`     | 8  | `uint64_t` | |
| `d`     | 8  | `double`   | |
| `n`     | 4  | `char[4]`  | text, zero-padded, not necessarily terminated |
| `N`     | 16 | `char[16]` | text |
| `Z`     | 64 | `char[64]` | text |
| `a`     | 64 | `int16_t[32]` | never delivered |

A packet whose length is too short for its layout's fields is not delivered.

The decode turns each message into a topic, declared at its first row, so a message without rows gets none. Each
instance of a multi-instance message is its own topic (Step 6). UNIT, MULT, FMTU and FILE describe the log itself and
never become topics. `MODE` gets an extra `ModeName` text field (see [mode_names.md](mode_names.md)).

---

## Step 5: Scale to Physical Values

For each field, from its FMTU ids:

```
multiplier = mult[fmtu.mult_id]           if FMTU gives one
           = 1                            if the id is '-'
           = implicit scale of the format if FMTU gives none ('?' or no FMTU)
unit       = unit[fmtu.unit_id]           ('-' and '?' give none)
value      = raw × multiplier
```

A field with a multiplier other than 1 is delivered as `double`; every other field keeps its native type.

**Example:** `TimeUS` has unit `'s'` and multiplier `'F'` (×1e-6): raw `12345678` → `12.345678 s`.

**Example:** an `L` latitude with multiplier `'G'` (×1e-7): raw `-351332423` → `-35.1332423 deg`.

---

## Step 6: Split Multi-Instance Messages

Messages such as `GPS`, `IMU` and `MAG` carry an instance column. It is, in order of preference:

1. the field whose FMTU unit is `#`;
2. else a field labelled `I`, `Instance` or `Inst`.

Either way it must be a `B` or `M` (uint8) field. Each instance value becomes its own topic: `GPS/0`, `GPS/1`
(`GPS/#0` in the PJ3 plugin's official-compatible naming).

---

## Step 7: Skip Corrupt Bytes

When the bytes at the current position are not a usable packet, step forward one byte and try again. This covers:

- a missing `0xA3 0x95` header (common at the end of truncated or power-loss files);
- an id with no valid FMT yet;
- a packet that runs past the end of the file.

The bytes passed over are counted in `skipped_bytes`.

---

## Step 8: Index Embedded Files from FILE Messages

ArduPilot can embed on-vehicle files (diagnostics, crash dumps, Lua scripts, parameters) as `FILE` messages:

```
FileName  — file name, zero-padded
Offset    — byte position of this chunk in the original file
Length    — valid bytes in this chunk
Data[64]  — chunk bytes
```

The walk only records where each chunk lies in the log; nothing is copied into memory.

- **Versions:** the same file can be written several times in one log. In log order, a chunk that does not continue the
  current version starts a new one. The largest version that starts at offset 0 is used. See
  [file_decode_steps.md](file_decode_steps.md) for the rules.
- **Bad records:** a record whose `Length` is 0 or exceeds the size of `Data` is filtered out. Bytes after
  `Length` are not part of the file.
- **Missing head:** a file with no version that starts at offset 0 is listed but cannot be exported: missing bytes are
  never invented.
- **Names** keep valid UTF-8. Invalid bytes, control characters and a `%` followed by two hex digits are escaped as
  `%XX`. Export rejects any name that could escape the target folder or is invalid on common file systems.
- **No size limit:** export writes only bytes the log holds, so a corrupt `Offset` never causes a large allocation.
- **Export** streams the content back from the log. The SHA-256 of the content, taken at scan time, must still
  match before writing and again before the temporary file is moved into place, in case the log has changed. The
  temporary file is created exclusively, so an existing file or link is never written into.

**Files typically embedded on every arming:**

| Filename in BIN | Contents |
|---|---|
| `@SYS/uarts.txt` | UART configuration |
| `@SYS/memory.txt` | Heap / memory statistics |
| `@SYS/threads.txt` | Active thread list |
| `@SYS/timers.txt` | Timer usage |
| `@ROMFS/hwdef.dat` | Hardware definition (board pinout) |
| `@SYS/storage.bin` | Raw parameter storage |
| `crash_dump.bin` | Crash dump from previous run (if present) |
| `defaults.parm` | Compiled-in default parameters |

> Mission Planner's log browser surfaces these as downloadable attachments.
> `crash_dump.bin` is logged at 10× the normal rate to minimise logging time (~1 min for 450 KB).

---

## Step 9: Timestamps

- A row's time is its `TimeUS` (µs since boot), converted to ns.
- A row of a message without `TimeUS` takes the time of the last row that had one.
- **UTC:** the prescan takes the first `GPS` row with a 3D fix and a valid GPS week and time of week, converts its
  GPS time to UTC (accounting for leap seconds) and subtracts its boot time. When enabled, the decode adds this offset
  to every timestamp; without such a row the boot clock is kept.

---

## Summary

```
prescan:                                  # walk 1
    for each packet (Steps 1, 2, 7):
        UNIT / MULT / FMTU → tables       # Step 3
        VER / MSG          → vehicle
        GPS                → UTC offset   # Step 9
    resolve each message's units, scales and instance column (Steps 5, 6)

decode:                                   # walk 2
    for each packet (Steps 1, 2, 7):
        if first row of this topic: declare topic
        values = read fields (Step 4) × scales (Step 5)
        time   = TimeUS or last time, + UTC offset (Step 9)
        emit (topic, time, values)
        hand the row to the caller's collectors (e.g. MSG / MODE / ARM for markers)
```
