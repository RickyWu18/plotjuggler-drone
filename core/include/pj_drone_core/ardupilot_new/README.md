# ardupilot_new

Reader for ArduPilot DataFlash BIN logs. Namespace `pj_drone::ardupilot_new`. It replaces the older
`ardupilot/` module, which stays in the tree for now and shares nothing with this one except the generated
`.inc` tables.

The design goal: **each job walks the file exactly once**, and everything that job needs is collected in that one
walk.

## One walk, many collectors

Every job is the same thing: `walk()` over the log with a list of collectors.

- **`walk()`** (`walk/walk.hpp`) frames the packets (`A3 95 <id>`, resync after corruption), keeps the first valid FMT
  definition of each id, checks that a row fits its layout and hands it, as a `RowView`, to the collectors that want
  its message. It knows nothing about units, scales, instances or which messages are data.
- **A `Collector`** (`walk/collector.hpp`) is asked `wants(layout)` once when a layout comes into force for an id,
  receives `onRow(row)` for the ids it wanted, and `finish(result)` at the end. `onRow` returns an `Action`:
  `kContinue`, `kUnsubscribe` (this id only), `kStop` (`Status::kStopped`) or `kFail` (`Status::kFailed`).
- **A `FieldBinding<T>`** (`walk/field_binding.hpp`) finds one field by `"MESSAGE.Field"` and checks its format against
  `T`; `bindAll()` binds several. `std::optional<T>` makes a field optional.

| Job | Entry point | Collectors in the walk | Result |
| --- | --- | --- | --- |
| Prescan | `prescan(log, ScanOptions)` | message info (units), vehicle, GPS offset | `PrescanResult` |
| Decode | `decode(log, info, DecodeOptions, sink, collectors)` | the topic writer (to the sink), then `collectors` | `DecodeResult` |
| Anything else | `walk(log, collectors, progress)` | the caller's | `WalkResult` |

A host that imports a log runs prescan, then decode, passing the collectors it wants (for example a
`MessageCollector` for markers) to decode. A host that only shows information (a dialog) builds the collectors it
needs and calls `walk()` itself.

## Layout

```
ardupilot_new/
  prescan, decode              the two jobs; prescan.hpp has PrescanResult, what decode needs
  topic_sink.hpp               what a host implements to receive rows
  log_metadata                 decode's topic descriptions (built in per vehicle, or the user's)
  walk/                        the walk and what a collector sees
    walk, format, layout, row_view, collector, field_binding, le, value_codec
  collectors/                  one collector per file, each with the types it produces
    message_info               the prescan's: units, scales and instance columns (MessageInfo)
    vehicle, gps_offset        the vehicle (VehicleInfo) and the boot clock to UTC offset
    parameter, message, arm,   PARM, MSG, ARM, MODE (ModeOverride, the type of a mode table, and
    mode, file                 resolveModeOverride, which picks a log's table), FILE (EmbeddedFile)
  tools/                       what a host does with the collectors' results
    parameter_tools            filter, format and save parameters
    embedded_file_tools        stream, check and export embedded files
    mode_tools                 read a user's mode file (JSON or MAVLink XML)
```

Dependencies only point one way: `walk` <- `collectors` <- `tools`, and `collectors` <- `prescan` <- `decode`. A
collector never uses a tool, and neither does decode. There is no `common/`: each type lives with the module that
produces it.

A collector that gathers rows keeps them until `take()`. MSG, ARM and MODE rows are on the boot clock; `take()` adds
the offset it is given, and `ModeCollector::take()` names the modes with the table it is given, both only known once
the whole log is read. After a decode, give them `DecodeResult::time_offset_ns` and `DecodeResult::mode_table`: the
clock and the table decode chose for the samples, so markers and curves always agree.

## Key design points

- **What is fixed when.** A `MessageLayout` is what the FMT row says and never changes. Units, scales and the delivered
  type of each field are only known once the whole log is read (UNIT / MULT / FMTU rows may come late): they are in
  `PrescanResult` (`MessageInfo::fields`), never in a layout. A collector therefore only ever sees layouts and raw values,
  the same in every job.
- **Format characters live in one table** (`walk/format`): size, kind, native type, half-float flag and implicit
  scale. No other file compares format characters. A FMT row with a character the table lacks gives no layout and
  counts as a `fmt_errors`; its packets are stepped over until a valid FMT row for the id arrives.
- **Time.** `RowView::timeNs()` is the row's own TimeUS, or nullopt for a message without one. Decode delivers such a
  row at the time of the last data row that had one (EKF replay messages, for instance); the walk itself never
  carries a time over.
- **A topic is declared at its first row.** Decode declares one topic per message, or per instance of a message with
  instances, right before that topic's first row: a message without rows gets none. Prescan only reads the UNIT,
  MULT, FMTU, VER, MSG and GPS rows.
- **Instances** matter only to decode, which has the prescan's answer: the column the FMTU unit `#` names, else one
  labelled `I`, `Instance` or `Inst`, with a `B` or `M` format, from the FMTU rows of the whole log (in the
  `MessageInfoCollector`). A collector that cares about instances binds the instance column like any other field.
- **Embedded files are not copied.** `EmbeddedFile` keeps chunk positions only; `streamEmbeddedFile` reads the content
  back from the log on demand, and a file with gaps is never exported with invented bytes.

## Usage

### Import a log (prescan, then decode)

```cpp
using namespace pj_drone::ardupilot_new;

ByteSpan log = /* the whole file, e.g. memory-mapped */;

PrescanResult info = prescan(log);
if (info.status != Status::kOk) return;

DecodeOptions opt;
opt.use_gps_time = true;               // UTC axis when the log has a valid GPS time

MessageCollector messages;             // gathered during the same walk
ModeCollector modes;

MyTopicSink sink;                      // implements TopicSink
DecodeResult r = decode(log, info, opt, sink, {&messages, &modes});

// The clock and the mode table decode chose for the samples (r.mode_table is valid while `opt` is).
std::vector<LogMessage> texts = messages.take(r.time_offset_ns);
std::vector<ModeChange> changes = modes.take(r.time_offset_ns, r.mode_table);
r.last_time_ns;                        // boot-clock time of the last delivered row
```

`TopicSink` has two methods: `declareTopic(const TopicDecl&) -> size_t` returns a topic handle, and
`append(topic, timestamp_ns, values, count) -> bool`. Returning `false` from `append` ends the decode with
`kFailed`.

### Show log information (walk with the collectors you need)

```cpp
ParameterCollector parameters;
FileCollector files;
VehicleCollector vehicle;
WalkResult r = walk(log, {&parameters, &files, &vehicle});

r.status;                                         // how the walk ended
std::vector<Parameter> params = parameters.take();  // last value of every parameter
std::vector<EmbeddedFile> index = files.take();     // EmbeddedFile index
VehicleInfo v = vehicle.info();
```

For MSG, ARM or MODE rows on the UTC clock, add a `GpsOffsetCollector` and give `take()` its `offset()`; name MODE
rows with `resolveModeOverride(user_tables, vehicle.info())`.

### Export embedded files

```cpp
std::vector<const EmbeddedFile*> chosen = /* from files.take() */;
ExportResult out = exportEmbeddedFiles(path, chosen, dir, OverwritePolicy::kOverwrite);
```

Use `checkEmbeddedFile` first to show the status (`kOk`, `kWarning`, `kCannotExport`).

### Write a custom collector

```cpp
class MaxAlt : public Collector {
 public:
  bool wants(const MessageLayout& l) override { return alt_.bind(l); }  // false unless BARO with an Alt
  Action onRow(const RowView& row) override {
    max_ = std::max(max_, alt_.read(row));  // raw: no unit multiplier
    return Action::kContinue;
  }
 private:
  FieldBinding<double> alt_{"BARO.Alt"};
  double max_ = 0;
};

MaxAlt c;
walk(log, {&c});  // or decode(log, info, opt, sink, {&c})
```

A collector reading several messages binds them all in `wants()`:

```cpp
bool wants(const MessageLayout& l) override { return bindAll(l, build_, firmware_) || bindAll(l, text_); }
```

## Tests and tools

- Unit tests are in `core/tests/ardupilot_new/` (suite names end in `New` where they would collide with the old
  module's tests). `bin_builder.hpp` builds synthetic logs.
- `pj_drone_ardupilot_compare <log> [reordered.BIN | --speed | --dump | --digest]` compares this module with the old
  one on a real log and times both; `--digest` prints the new module's output alone, to diff two builds of it. It is
  built only when `PJ_BUILD_TESTS` is on.
