# FILE Message Decoding Steps

For the packet format, see section 8.20 of
[ardupilot_bin_format.md](ardupilot_bin_format.md).
For reassembly rules, this document takes precedence.

## 1. Decoding steps

1. Read every `FILE` packet in log order. Order is defined by position in the log.
2. Assign each chunk to a version of its `filename` using the rules in section 2.
   Use only the first `length` bytes of `data`.
3. After reading the whole log, select the default version of each `filename` (section 3).
4. List every `filename`, and export only versions that start at `offset` 0 (section 4).

Do not collect all chunks first and sort them by `offset`. That mixes different
versions together.

## 2. Version rules

ArduPilot can write the same file several times in one log, for example on every arming.
A version is a run of chunks in which each chunk starts exactly where the previous one
ended.

Each `filename` has one current version. `expected` is `offset + length` of its last
chunk. Apply the first rule that matches:

| Order | Condition | Action |
|---|---|---|
| 1 | `length` is 0 or greater than 64 | Filter out the chunk |
| 2 | `offset == expected` | Append to the current version |
| 3 | Anything else | Start a new version with this chunk |

- The first valid chunk of a `filename` always starts a version.
- Earlier versions are kept unchanged. New data never overwrites them.
- A version whose first chunk has `offset != 0` has lost its head. It cannot be exported.
- Rule 1 does not change the current version. If the filtered chunk left a hole, the next
  chunk does not match `expected` and starts a new version.
- After the whole log is read, versions of a `filename` with the same SHA-256 are reduced to
  the latest one. Versions with and without their head are compared separately.
- `length < 64` has no special meaning. It does not reliably mark the end of the file.

## 3. Version selection

All versions with different content are kept, and the caller decides which one to export.
By default, select one version per `filename`:

1. If there are versions that start at `offset` 0, select the largest one. If several have
   the same size, select the latest one.
2. If there are none, select the version with the most data. It is only listed, never
   exported.

The largest version is preferred because a write can be cut short: arming again restarts
the files from the beginning, and the log can end at any time.

## 4. Listing and export

- List every `filename` once. Show which version was selected and how many there are. In PJ4
  the user can select another version; only the selected one is exported. PJ4 leaves
  out versions without their head, and files with no version left.
- Export only a version that starts at `offset` 0.
- Do not use `filename` directly as an output path. Escape invalid bytes and control
  characters, remove dots and spaces at the end of each path component, and reject any name
  that could leave the target folder or is invalid on common file systems.

| Status | Condition |
|---|---|
| `OK` | The selected version starts at `offset` 0, and the file name is safe |
| `Cannot export` | The selected version does not start at `offset` 0, no valid chunk, or unsafe file name |

`OK` means continuous from `offset` 0. It does not guarantee that the file was written to
its end.

## 5. Limitations

- The log does not record the original file size or mark the end of a file. If every
  version was cut short, the result is still `OK`.
- If a chunk is lost or corrupt, the version ends there. Only the part before it can be
  exported, and the result is still `OK`.
- The largest version is not always the latest one.
- If a version lost its head and its first remaining chunk has `offset == expected`, it is
  appended to the previous version. This cannot be detected.
- `filename` holds only 16 bytes, so different source files can share a name. They are
  treated as versions of one file.
- Two files with the same name that are written at the same time cannot be reliably
  separated.
