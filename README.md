# GCode Streamer

This component implements a TCP-based relay between a 3D-printer-style serial
controller (via a UART bus) and a network client. It accepts GCode lines over
a TCP socket, forwards them to the serial device, and streams the serial
device's responses back to the client. It is also registered as a
`binary_sensor` (active while a TCP client is connected).

> **Note:** This component needs a `wifi:` or `ethernet:` entry. It uses the
> shared `socket` TCP listener instead of a platform-specific TCP library, and
> is compile-tested on ESP8266, ESP32, RP2040 and LibreTiny (BK72xx), which
> covers all three socket implementations.

## Configuration

Not part of an ESPHome release yet, so the first two lines pull the component from
this repository; the rest is a complete setup — the serial link to the printer, the
TCP port, and printer power switched by a relay:

```yaml
external_components:
  - source: github://ABrocksdorff/gcodestreamer
    components: [gcodestreamer]

wifi:
  ssid: MySSID
  password: password1

uart:
  tx_pin: GPIO1
  rx_pin: GPIO3
  baud_rate: 115200

switch:
  - platform: gpio
    name: "Printer power"
    id: printer_power
    pin: GPIO12
    inverted: true
    restore_mode: ALWAYS_OFF

gcodestreamer:
  name: Printer Relay
  port: 1212
  buffer_size: 32
  disconnect_gcode: [M140S0, M104S0, M107]
  filters:
    - delayed_off: 600s
  on_press:
    - switch.turn_on: printer_power
  on_release:
    - switch.turn_off: printer_power
```

> **Security:** the port has no password and no user: every machine that can
> open a TCP connection to it can home the axes and heat the nozzle and the
> bed. Restricting which machines may connect (`allowed_ips`, the same list
> `uart_tcp` and `tcp_uart` use) and keeping the printer on a network segment
> of its own are the controls; this component is not a safety boundary and must
> not be relied on as one.

### Variables

- `wifi:` (or `ethernet:`) — required. The component auto-loads `socket`, which depends on `network`, which pulls in `mdns`; `mdns` validates against a network interface.
- `uart:` — required. The UART bus must have both `tx_pin` and `rx_pin`.
- `disconnect_gcode` (list of strings, may be empty) — required. The lines queued when a
  TCP client disconnects; see below. There is no default on purpose: which lines make the
  printer safe is a decision only the operator can make, so an empty list
  (`disconnect_gcode: []`) has to be written down to opt out.

### Optional variables and internals

- `port` (integer, default `1212`): TCP port the component listens on.
  The Octoprint-style default is 1212 (as used by `pnwcs` plugins).
- `allowed_ips` (list of IPv4 addresses or networks, optional): which peers may
  connect, the same option the `uart_tcp` and `tcp_uart` servers have. Left out,
  every machine that can route to the port may connect.
- `buffer_size` (integer, 16..128, default `32`): Number of queued send lines
  (send queue capacity). One command line is at most 80 characters (the reason
  is under "Implementation notes"); both the send queue and the TCP receive
  buffer are sized from this value and reserved when the firmware is built.
  Static RAM cost is `2 * buffer_size * 81` bytes — one queue slot plus one
  staged TCP line, 80 bytes and a NUL each — and it shows up in the RAM figure
  the build reports: roughly 2.5 KB at 16, 5 KB at the default of 32, 10 KB at
  64, and 20 KB at the maximum of 128. The size is fixed in the image, resident
  in static RAM from compile time, so it neither grows nor shrinks while the
  device runs.
  An active TCP connection adds the socket's own buffers plus a 1 KB
  outgoing buffer the component fills before handing lines to the stack.
  On ESP8266 the limit is 64 (10 KB); a larger value is refused at config
  time, and one that does not fit the device's RAM makes the build fail to link
  instead of running out of memory later. The default of 32 (5 KB) is the safe
  value there: the ESP8266 shares one pool of RAM between static data, the heap
  and the WiFi stack, and leaves around 20 KB of heap with `api`, `ota` and
  `mdns` enabled, around 10 KB with `web_server`, so leave room for the rest of
  your firmware. Raise it if your client sends faster than the printer drains
  the queue, and if the build stops linking, set `buffer_size: 16` (2.5 KB).
  The TCP side is `buffer_size * 81` bytes on its own (at 32, 2,592 bytes), and
  a print is the usual way to reach the top of it: a client that sends a whole
  file without waiting for the printer's `ok` has those lines pile up there
  while the send queue stays full, so the device stops reading from the client
  and the client's own send blocks until the printer has caught up. A
  29,173-line print measured 2,566 of those 2,592 bytes at `buffer_size: 32`,
  so the default leaves little room on a busy link; when the staged bytes fill
  the buffer with no whole line in them, the device logs `RX buffer full` and
  closes the connection. On ESP8266, 64 is the largest the config guard
  accepts, as above.
- `printer_timeout` (time period, `1s`..`900s`, default `10s`): How long the
  printer may say nothing at all before the component re-sends the last line.
  Every answer from the printer restarts the clock: `ok` (line accepted), and
  `wait:` or `echo:busy:` (still working). Marlin sends `wait:busy: processing`
  about every two seconds while its planner is full, which is what keeps the
  link up through a minutes-long `M109`/`M190` heat soak without ever
  re-sending a move. Raise this value if your firmware goes quiet for longer
  than it without sending `wait:`; lower it if your printer answers fast and
  you want a stuck link noticed sooner. Giving up takes five of these windows
  (`MAX_OPTIMISTIC_RESENDS`), so the total silence tolerated before the
  connection closes is five times the value: 50 s by default, up to 75 min at
  the `900s` maximum.
- `boot_gcode`, `connect_gcode` (list of strings, default `[]`): GCode lines queued at
  firmware boot, and when a TCP client connects. Nothing is sent at either moment unless
  you list lines. See `disconnect_gcode` under "Variables" for the required third list,
  queued when a client disconnects. An empty list sends
  nothing at that moment; the line-number counter is re-initialized on both edges
  either way. At most `MAX_SAFETY_LINES` (8) lines per list, each 1 to 80 bytes,
  and no newline, carriage return or NUL byte. Write the bare command: the component
  puts the `N<line>` prefix and the `*<checksum>` suffix on the wire itself, so those
  must not be part of the line.
  - A `connect_gcode` home (`G28X`) moves the carriage on *every* client connect,
    including a reconnect in the middle of a print.
  - If a link-state automation switches off the printer's power (the usual GPIO relay
    pattern), the queued `disconnect_gcode` lines never reach the printer unless that
    relay is held on past the edge: see `delayed_off` under "Configuration".
  - `M110`, which syncs the printer's line counter, is sent on the link edges only,
    so a line in `boot_gcode` goes out without that sync.

## Usage

Connect a TCP client to `<host>:<port>` and send GCode lines
(one per line, `\n`-terminated). Lines are sent to the serial device;
serial responses are relayed back. The standard printer `ok <n>`
handshake and line-number protocol are handled automatically,
including an optimistic resend policy when acknowledgements are missed.
A printer that reports itself busy is given more time to answer, not a
re-sent line. The silence that counts as "gone quiet" is `printer_timeout`.

Streaming a file and logging what the printer answers:

```sh
cat GCODE.FILE | nc 3DPRINTER 1212 | tee LOG.FILE
```

On TCP connect and disconnect the line-number counter is re-initialized and the lines
you listed are queued: `disconnect_gcode` when a client drops, `connect_gcode` when one
arrives. `disconnect_gcode` has no default and must be configured, `connect_gcode`
defaults to nothing, and the printer is not touched at firmware boot unless you set
`boot_gcode`.

Only one client is served at a time. A client that connects while another one
is still connected waits in the network stack until the first one closes.

The component doubles as a binary sensor: it reports `on` while a TCP
client connection is active. `on_press` runs when a client connects, `on_release`
when one drops, and `filters` applies to that sensor; the relay and its automations
are in the configuration above.

`delayed_off` is not decoration. `on_release` runs the moment the client goes away,
so with no delay the relay cuts the printer before its `disconnect_gcode` lines have
been sent; keep the delay longer than those lines need to drain.

### Control directives (sent from the TCP client, case-insensitive)

Lines starting with `;` are interpreted as control commands, not GCode.
Each toggle persists until the connection closes.

| Directive | Effect |
|---|---|
| `;RELAYIN` / `;NORELAYIN` | Prepend each printer response sent to the client with an extra `<ms> recv <line>` echo line |
| `;RELAYOUT` / `;NORELAYOUT` | Echo every command sent to the printer back to the client as `<ms> send <line>` |
| `;DEBUG` / `;NODEBUG` | Send a `<ms> dbug bs N qs N fh N ...` heartbeat to the client every 5 s |
| `;QUIET` / `;NOQUIET` | Stop forwarding printer responses to the client (`;RELAYIN`/`;RELAYOUT` still work when enabled) |
| `;EXIT` | Disconnect the TCP client (`Bye Bye`) |
| `;NOEXIT` | Sent by the client, suppresses the automatic disconnect after 5 minutes of an idle, empty queue (one-way; `;EXIT` still works, and the "Printer off-line" close path is unaffected). There is no TCP keepalive, so this idle close is the only thing that notices a client that vanished without saying goodbye: with it suppressed, `disconnect_gcode` never runs for that client, and a heater left on stays on |
| `;LLWARNONLY` / `;NOLLWARNONLY` | A client line longer than 80 characters only warns and is dropped, keeping the connection (default: it also closes the connection) |

## Implementation notes

- No heap allocation for the buffers at all: the send queue is a fixed ring of
  `buffer_size` slots, and incoming data is staged in a separate fixed
  buffer of `buffer_size * 81` bytes, both reserved when the firmware is
  built. Together they cost `2 * buffer_size * 81` bytes of static RAM (see
  "Optional variables and internals" above), and `setup()` allocates nothing.
- A TCP line longer than 80 characters closes the connection with a
  `Line too long` warning; with `;LLWARNONLY` only that line is dropped and
  the connection stays up. If the entire RX buffer fills with no newline, a
  separate `RX buffer full` warning fires and closes the connection either
  way.
- A command the component puts on the wire is framed as `N` + up to 10
  line-number digits + the body + `*` + up to 3 checksum digits. Marlin
  buffers one command as a block of 96 bytes (`MAX_CMD_SIZE` 96: 95
  characters + a newline), so the body is capped at 80 characters
  (`MAX_COMMAND_LENGTH`): 1 + 10 + 80 + 1 + 3 = 95 always fits, whatever the
  line number. The cap is not politeness. Measured against Marlin 2.1.2.5:
  a 96-byte framed block is truncated at Marlin's buffer, the leftover
  parses as its own line, and the bare `ok` it answers plus the checksum
  error make the component re-send the identical frame forever — 790
  transmissions in 15 s with the link staying open.
- Printer-driven re-sends are capped: a checksum error, a line-number error,
  or the `Resend:` request that accompanies them re-send the last line at
  most `MAX_ERROR_RESENDS` (3) times; on the fourth consecutive error the
  line is dropped with a `Dropped line` warning naming it, and the next
  queued line goes out. A printer that says nothing at all takes the
  `printer_timeout` path instead, and after `MAX_OPTIMISTIC_RESENDS` (5)
  unanswered windows the connection closes as `Printer off-line`.
- Lines from the printer are passed through in pieces of up to 95 characters
  (`MAX_SERIAL_LINE_LENGTH`); a longer line is split at that bound rather than
  dropped, and one `Serial line longer than` warning names it. That bound is
  separate from the 80-character send cap and is not lowered to it: Marlin's
  own M503 header comments run 81 to 92 characters, so they arrive in a single
  piece. Marlin's M115 `FIRMWARE_NAME:` reply is longer than 95 characters and
  reaches the client in pieces. Only the piece that starts the line is read
  as a protocol line, so a break that lands in front of `Resend:` or `ok` in the
  middle of a long reply does not re-align the line number or re-send anything.
- The `*<checksum>` a client puts at the end of its own line (one to three hex
  digits after the last `*`) is dropped and replaced by the one the component
  calculates. The rest of the line reaches the printer as it was typed: blanks
  and letter case are kept, so an `M117` display message arrives on the screen
  exactly as the client wrote it. A comment after a `;` is cut off, and a line
  number the client already sent is left in the text — the component numbers
  the line itself.
- Free-heap statistics are included in the `;DEBUG` heartbeat.

## How this was made

A rewrite by an AI coding agent of a project of mine that had already run for
three years. The agent produced the implementation, the measurements quoted
above, the documentation and the commit history; the human review was a real
one, and `buffer_size` and `printer_timeout` were settled against the printer
rather than guessed. What the old build had learned about that machine had to be
earned again, so treat those two values as calibration, not defaults.

The security note near the top is not boilerplate. Read it before you put a
heater and a moving bed on the other end of this port.
