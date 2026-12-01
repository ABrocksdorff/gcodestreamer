#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/socket/tcp_client_link.h"
#include "esphome/components/socket/tcp_listener.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/application.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

namespace esphome::gcodestreamer {

static constexpr uint8_t MAX_OPTIMISTIC_RESENDS = 5;
// Consecutive error-driven resends allowed for one queued line before it is dropped:
// a checksum error, a line-number error, or the 'Resend:' request that accompanies them.
// Uncapped, Marlin's truncated-frame errors and the bare 'ok' they leave behind re-send
// the same frame forever (bench: 790 sends in 15 s).
static constexpr uint8_t MAX_ERROR_RESENDS = 3;
// Marlin 2.1.2.5 buffers a block of at most 96 bytes (MAX_CMD_SIZE 96: 95 chars + LF).
static constexpr size_t MAX_COMMAND_LENGTH = 80;
// Piece size for a line from the printer, and the bound every serial relay buffer is cut
// to. Marlin's 96-byte block limits only a command we send; a reply from the printer has no
// such ceiling, so a reply longer than this is forwarded in pieces instead of dropped. 95 is
// not a limit that loses text: it is what Marlin's M503 header comments (81-92 chars) need
// in order to arrive in a single piece.
static constexpr size_t MAX_SERIAL_LINE_LENGTH = 95;
// One client write that the link's outgoing buffer had no room for is held here and
// tried again at the next write. Sized for the biggest stamped relay line: a full piece
// or a full sent frame, its "<ms> recv "/" send " stamp, the newline and the NUL.
static constexpr size_t TX_PENDING_LENGTH = MAX_SERIAL_LINE_LENGTH + 1 + 1 + 10 + 6;
// Upper bound on configured boot/connect/disconnect lines, mirrored in Python so an
// over-long list is refused at config time instead of dropped from the queue here.
static constexpr size_t MAX_SAFETY_LINES = 8;
// Sent wire line: 'N' + up to 10 line-number digits + up to MAX_COMMAND_LENGTH text +
// '*' + up to 3 checksum digits (uint8_t) + NUL. 1 + 10 + 80 + 1 + 3 = 95 chars, so one
// framed line always fits Marlin's 96-byte block for any uint32 line number; a 96-byte
// frame is truncated on the wire, and the leftover's 'ok' plus the checksum error
// re-send it forever. +NUL is 96; one more byte is the relay echo's '\n', which is what
// pays for relay_serial_out_ in gcodestreamer.cpp, asserted below.
static constexpr size_t MAX_SENT_LINE_LENGTH = MAX_COMMAND_LENGTH + 1 + 1 + 10 + 1 + 3 + 1;
// Queue depth comes from the GCODSTREAMER_BUFFER_SIZE define that `to_code` emits. The queue
// and the TCP staging buffer are `cg.static_buffer()` arrays in the generated main.cpp, so the
// size is fixed at link time: a too-large buffer_size fails the build, not the running device.
static constexpr uint16_t BUFFER_SIZE = GCODSTREAMER_BUFFER_SIZE;
static constexpr size_t RX_CAPACITY = BUFFER_SIZE * (MAX_COMMAND_LENGTH + 1);
static constexpr uint32_t MAINTENANCE_INTERVAL_MS = 10 * 1000UL;
static constexpr uint32_t DEBUG_INTERVAL_MS = 5 * 1000UL;
// Both jobs are scheduler intervals. Ids are per component instance, so they start at 0.
static constexpr uint32_t MAINTENANCE_INTERVAL_ID = 0;
static constexpr uint32_t DEBUG_INTERVAL_ID = 1;
// Dead-air window when no printer_timeout is configured. A real Marlin planner
// under load was measured 2.0 s between answers, and its "wait:" replies come
// about every 2 s, so the old 3 s left barely a second of slack.
static constexpr uint32_t DEFAULT_PRINTER_TIMEOUT_MS = 10 * 1000UL;
static constexpr uint32_t TCP_IDLE_TIME_MS = 5 * 60 * 1000UL;
static constexpr uint16_t READ_TIMEOUT_MS = 100;

/// Parse the run of ASCII digits at the end of `line` as a uint32_t.
/// Returns nullopt if the line has no trailing digits, if the digit run is
/// longer than 10 characters, or if the digits do not fit in uint32_t.
inline optional<uint32_t> parse_trailing_uint(const char *line) {
  size_t end = strlen(line);
  size_t start = end;
  while (start > 0 && line[start - 1] >= '0' && line[start - 1] <= '9') {
    start--;
  }
  const size_t len = end - start;
  if (len == 0 || len > 10) {
    return {};
  }
  char digits[11];
  memcpy(digits, line + start, len);
  digits[len] = '\0';
  return parse_number<uint32_t>(digits);
}

/// True if `line` starts with the exact byte sequence `prefix`.
inline bool starts_with(const char *line, const char *prefix) {
  while (*prefix != '\0') {
    if (*line != *prefix) {
      return false;
    }
    line++;
    prefix++;
  }
  return true;
}

/// Marlin/RepRap protocol checksum: XOR of every byte in `line`.
inline uint8_t checksum_line(const char *line) {
  uint8_t checksum = 0;
  for (const char *p = line; *p != '\0'; p++) {
    checksum ^= static_cast<uint8_t>(*p);
  }
  return checksum;
}

struct SendLine {
  std::array<char, MAX_COMMAND_LENGTH + 1> text{};
};

class GCodeStreamer : public uart::UARTDevice, public binary_sensor::BinarySensor, public Component {
 public:
  GCodeStreamer(uint16_t port, SendLine *queue, char *rx_buf, uint32_t printer_timeout_ms = DEFAULT_PRINTER_TIMEOUT_MS)
      : queue_(queue), rx_buf_(rx_buf), printer_timeout_ms_(printer_timeout_ms) {
    this->link_.set_port(port);
  }

  void setup() override;
  void loop() override;
  void dump_config() override;
  void on_shutdown() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

#ifdef USE_SOCKET_IPV4_ALLOW
  /// Peers that may connect; the allow list lives in the shared listener. An
  /// unset list keeps every peer, as before.
  void set_allow(const socket::Ipv4AllowEntry *entries, size_t count) { this->listener_.set_allow(entries, count); }
#endif

  /// Each list is a codegen braced list of string literals, which have static
  /// lifetime, so only the pointers are copied.
  void set_boot_gcode(std::initializer_list<const char *> lines) {
    set_safety_gcode(this->boot_gcode_, this->boot_gcode_count_, lines);
  }
  void set_connect_gcode(std::initializer_list<const char *> lines) {
    set_safety_gcode(this->connect_gcode_, this->connect_gcode_count_, lines);
  }
  void set_disconnect_gcode(std::initializer_list<const char *> lines) {
    set_safety_gcode(this->disconnect_gcode_, this->disconnect_gcode_count_, lines);
  }

 protected:
  void run_maintenance_();
  void run_debug_();
  void write_to_serial_();
  void read_from_serial_();
  void read_from_client_();
  void write_to_client_(const char *text);
  /// Hand back the held piece once the outgoing buffer has room; loop() calls this every
  /// pass, so a held piece does not wait on an unrelated write.
  void flush_pending_();
  /// Note that client output was thrown away; the warning comes out once per connection.
  void note_tx_drop_();
  void sync_link_();
  void process_tcp_buffer_();
  void end_serial_line_();
  /// Relay `line` to the client; parse it as a protocol line only when it is the first
  /// piece of a split line, i.e. when it holds the real line head.
  void dispatch_serial_line_(const char *line, bool first);
  void serial_in_(const char *line);
  void relay_serial_in_(const char *line);
  void relay_serial_out_(const char *line);
  void send_line_();
  void reset_state_();
  void queue_gcode_(const char *const *lines, size_t count);
  static void set_safety_gcode(std::array<const char *, MAX_SAFETY_LINES> &list, size_t &count,
                               std::initializer_list<const char *> lines) {
    const size_t n = lines.size() < MAX_SAFETY_LINES ? lines.size() : MAX_SAFETY_LINES;
    for (size_t i = 0; i < n; i++) {
      list[i] = lines.begin()[i];
    }
    count = n;
  }
  bool is_queue_empty_() const;
  bool is_queue_full_() const;
  const char *queue_front_() const;
  void queue_pop_();
  void queue_push_(const char *line);

  HighFrequencyLoopRequester high_freq_;

  socket::TcpClientLink link_;
  socket::TcpListener listener_;
  // The link state loop() saw last; edges run sync_link_().
  bool link_was_up_{false};
  // The TX overflow warning is logged at most once per connection.
  bool tx_drop_logged_{false};
  // A client write the outgoing buffer could not take, kept whole so a split printer line
  // is not left with a hole in it, and put back at the next write once there is room.
  char tx_pending_[TX_PENDING_LENGTH]{};
  size_t tx_pending_len_{0};
  // Codegen-owned storage sized by GCODSTREAMER_BUFFER_SIZE; outlives the component.
  SendLine *queue_{nullptr};
  char *rx_buf_{nullptr};
  // Configured safety lines. The object itself is placement-new'd into a file-scope
  // pstorage array, so these sit in static RAM and nothing is allocated at setup().
  std::array<const char *, MAX_SAFETY_LINES> boot_gcode_{};
  std::array<const char *, MAX_SAFETY_LINES> connect_gcode_{};
  std::array<const char *, MAX_SAFETY_LINES> disconnect_gcode_{};
  size_t boot_gcode_count_{0};
  size_t connect_gcode_count_{0};
  size_t disconnect_gcode_count_{0};
  size_t queue_head_{0};
  // Next free slot; kept in step with head and count instead of recomputed.
  size_t queue_tail_{0};
  size_t queue_count_{0};
  size_t rx_len_{0};
  // A read stopped before EAGAIN; ready() stays false until new data arrives.
  bool rx_pending_{false};
  bool rx_full_flag_{false};
  bool line_too_long_flag_{false};
  // ;LLWARNONLY: an over-long line only warns and is dropped, no close.
  bool line_warn_only_flag_{false};
  char line_to_send_[MAX_COMMAND_LENGTH + 1]{'\n'};
  bool ready_to_send_flag_{true};
  bool resend_last_line_flag_{false};
  bool relay_serial_in_flag_{false};
  bool relay_serial_out_flag_{false};
  bool quiet_flag_{false};
  bool no_exit_flag_{false};
  // A frame has gone out on the wire since the link came up. A 'Resend:' before that -
  // a stale byte from an earlier session - would frame the line_to_send_ placeholder.
  bool line_sent_{false};
  bool debug_enabled_{false};
  uint16_t optimistic_resends_{0};
  // Consecutive error-driven resends of the current line_to_send_: a checksum error,
  // a line-number error, or the 'Resend:' request that accompanies them.
  uint8_t error_resends_{0};
  // How long the printer may say nothing before the last line is re-sent.
  uint32_t printer_timeout_ms_{DEFAULT_PRINTER_TIMEOUT_MS};
  // Deadline armed on every send; "ok", "wait:" and "echo:busy:" push it out.
  uint32_t printer_timeout_{0};
  uint32_t line_number_{0};
  uint32_t last_send_serial_{0};
  uint32_t last_recv_serial_{0};
  uint32_t last_recv_tcp_{0};
  // Window counter reported by the debug heartbeat; reset when the heartbeat is sent.
  // 32-bit: a loop that fast passes 65535 inside one 5 s window.
  uint32_t loops_{0};

  char serial_line_[MAX_SERIAL_LINE_LENGTH + 1]{};
  size_t serial_line_len_{0};
  uint32_t serial_line_start_{0};
  // False once a line has been split: the piece being filled is a continuation, so it
  // carries no protocol keywords. Back to true only when a real '\n' ends the line - a
  // dead-air flush is not, or a fragment behind a slow printer would be read as a head.
  bool serial_line_first_piece_{true};

  // The +1 is the NUL slot for a full 95-char piece. Shrinking the array puts that
  // write past the end and onto serial_line_len_, which the same function zeroes
  // again, so neither a test nor ASan would notice.
  static_assert(sizeof(serial_line_) == MAX_SERIAL_LINE_LENGTH + 1, "serial_line_ lost its NUL slot");
  // The send-path snprintf sizes follow from MAX_SENT_LINE_LENGTH by arithmetic, with no
  // slack: a frame is 95 chars + NUL, and the extra byte is the relay echo's newline.
  static_assert(MAX_SENT_LINE_LENGTH == 1 + 10 + MAX_COMMAND_LENGTH + 1 + 3 + 1 + 1,
                "MAX_SENT_LINE_LENGTH no longer matches its arithmetic");
  static_assert(MAX_SENT_LINE_LENGTH + 10 + 6 == 10 + 6 + MAX_SERIAL_LINE_LENGTH + 1 + 1,
                "relay_serial_out_ no longer fits a frame plus its stamp and newline");
  // A held write has to fit the longest stamped relay line any caller builds: a 10-digit
  // stamp, " recv ", a full 95-char piece and its newline. tx_pending_ holds strlen bytes.
  static_assert(TX_PENDING_LENGTH - 1 >= 10 + 6 + MAX_SERIAL_LINE_LENGTH + 1,
                "tx_pending_ no longer fits a full stamped piece");
};

}  // namespace esphome::gcodestreamer
