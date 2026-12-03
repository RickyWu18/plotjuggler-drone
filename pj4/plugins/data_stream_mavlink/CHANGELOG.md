# Changelog

## [Unreleased]

### Fixed
- All messages are stamped with the wall-clock receive time. Before, a message with a non-zero `time_usec` /
  `time_boot_ms` used that value, which is time since boot on most autopilots, while other messages (HEARTBEAT,
  SYS_STATUS, ...) used the receive time, so one stream mixed two clocks decades apart. `time_usec` / `time_boot_ms`
  are still plotted as regular fields. (#26)
- A link that stops receiving (TCP connection closed by the remote, serial device unplugged, read error) now ends the
  stream with an error naming the link. Before, the source kept running with no data and no error. (#27)
- A saved serial port that is not plugged in when the config is restored is kept: the dialog shows it as
  "<port> (not found)" and starting fails with "Serial port <port> not found". Before, the first listed port replaced
  it, was opened and was saved. The port list is read again on start, so a device plugged in after the dialog listed
  the ports is found. (#27)
- The baud list goes up to 921600 (230400, 460800 and 921600 added). A configured rate that is not in the list is
  added to it and selected; before, the combo showed 1200 while the link used the
  configured rate. (#27)
- Two MAVLink streams running at once no longer drop each other's messages. Every parser shared the MAVLink library's
  global framing state for channel 0, so bytes from one link broke the frames of the other, and starting one stream
  reset the other's partial frame. Each parser now keeps its own state.

## [0.1.0] - 2026-10-03

### Added
- First PJ4 port of the PJ3 `DataStreamMavlink` plugin: streams live MAVLink telemetry over UDP (default port 14550),
  TCP client (default `localhost:5760`) or a serial port (8N1, standard baud rates, default 57600), chosen in the
  connection dialog. Settings are remembered through the plugin config.
- Every message becomes a topic `mav/<sysid>.<compid>/<MSG_NAME>` (multiple vehicles stay separate); every numeric
  field is a pre-registered column, array fields are `<field>.<index>`, char fields are skipped.
- Timestamps follow PJ3: the payload's `time_usec` / `time_boot_ms` when present and non-zero, otherwise the wall-clock
  receive time. Stored as exact nanoseconds.

### Changed (vs. PJ3)
- Values keep their native MAVLink types (e.g. `uint64`) instead of being converted to `double`.
- A UDP bind failure is now reported as a start error (PJ3 failed silently). TCP and serial failures still show a
  warning message.
- Receive time is taken per datagram / read instead of once per read batch.

### Removed (vs. PJ3)
- The "Message Intervals..." window (message rates, `SET_MESSAGE_INTERVAL` commands). The PJ4 plugin only receives.
