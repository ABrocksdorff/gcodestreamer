#include "gcodestreamer.h"

#include "esphome/core/application.h"

#include <algorithm>
#include <cinttypes>
#include <cstring>
#include <memory>

namespace esphome::gcodestreamer {

ESPHOME_LOG_TAG(TAG, "GCodeStreamer");

void GCodeStreamer::setup() {
  ESP_LOGCONFIG(TAG, "Setting up ...");
  this->link_.begin(TAG);
  this->listener_.begin(TAG);

  // The queue and the TCP staging buffer are codegen storage handed to the
  // constructor; nothing is allocated here.

  // Bypass the filters with the boot state: a delayed_off filter would swallow this OFF,
  // leaving the entity without a state, and the first client would then be taken for the
  // initial state that `trigger_on_initial_state: false` silences - so on_press never fires.
  this->send_state_internal(false);
  this->queue_gcode_(this->boot_gcode_.data(), this->boot_gcode_count_);
  // Both jobs run far coarser than the main loop, so the scheduler arms them once here
  // instead of a timestamp gate on every pass of loop(). A scheduler callback runs in the
  // main loop, and App.get_loop_component_start_time() holds the dispatch tick's timestamp.
  this->set_interval(MAINTENANCE_INTERVAL_ID, MAINTENANCE_INTERVAL_MS, [this]() { this->run_maintenance_(); });
  // The scheduler arms an interval at a random point inside its first period, so the
  // first heartbeat lands 0-5 s after setup() and its lc window is that long, not 5 s.
  this->set_interval(DEBUG_INTERVAL_ID, DEBUG_INTERVAL_MS, [this]() {
    if (this->debug_enabled_) {
      this->run_debug_();
    }
  });
}

void GCodeStreamer::sync_link_() {
  const bool up = this->link_.connected();
  this->link_was_up_ = up;
  this->rx_len_ = 0;
  this->rx_pending_ = false;
  this->rx_full_flag_ = false;
  this->line_too_long_flag_ = false;
  this->line_warn_only_flag_ = false;
  this->debug_enabled_ = false;
  this->publish_state(up);
  this->reset_state_();
  if (up) {
    this->high_freq_.start();
    this->tx_drop_logged_ = false;
    // A piece left over from the peer that just went is not for this one.
    this->tx_pending_len_ = 0;
    this->last_recv_tcp_ = App.get_loop_component_start_time();
    this->queue_gcode_(this->connect_gcode_.data(), this->connect_gcode_count_);
    this->write_to_client_("GCodeStreamer ready\n");
    ESP_LOGI(TAG, "Client connected");
  } else {
    this->high_freq_.stop();
    this->queue_gcode_(this->disconnect_gcode_.data(), this->disconnect_gcode_count_);
    ESP_LOGI(TAG, "Client disconnected");
  }
}

void GCodeStreamer::read_from_client_() {
  if (this->is_queue_full_()) {
    // No slot for a parsed line; TCP flow control throttles the peer. Keep
    // asking: ready() may drop while the bytes still sit in the stack.
    this->rx_pending_ = true;
    return;
  }
  const size_t room = RX_CAPACITY - this->rx_len_;
  if (room == 0) {
    // process_tcp_buffer_() reports the overflow; keep what it has not parsed.
    this->rx_pending_ = true;
    return;
  }
  const ssize_t got = this->link_.read(reinterpret_cast<uint8_t *>(this->rx_buf_ + this->rx_len_), room);
  if (got <= 0) {
    // A dropped link (-1) is handled by sync_link_() on the next pass.
    if (got == 0) {
      this->rx_pending_ = false;
    }
    return;
  }
  this->rx_len_ += static_cast<size_t>(got);
  this->last_recv_tcp_ = App.get_loop_component_start_time();
  this->rx_pending_ = static_cast<size_t>(got) == room;
}

// Put back the piece the outgoing buffer had no room for. A failed replay is not a drop:
// the piece is still held, and the warning stays with the callers that do throw text away.
void GCodeStreamer::flush_pending_() {
  if (this->tx_pending_len_ == 0 || this->link_.tx_free() < this->tx_pending_len_) {
    return;
  }
  this->link_.queue(reinterpret_cast<const uint8_t *>(this->tx_pending_), this->tx_pending_len_);
  this->tx_pending_len_ = 0;
}

void GCodeStreamer::write_to_client_(const char *text) {
  this->flush_pending_();
  if (this->tx_pending_len_ != 0) {
    // The held piece still has no room. Nothing may overtake it: the client re-joins a
    // split printer line by concatenation, so a piece written out of order corrupts the
    // line it belongs to.
    this->note_tx_drop_();
    return;
  }
  const size_t len = strlen(text);
  if (this->link_.tx_free() < len) {
    if (len < sizeof(this->tx_pending_)) {
      // Hold the whole piece instead of dropping it: flush_tx() empties the outgoing buffer
      // at the end of this same loop pass, so a client that is only briefly behind loses
      // nothing, and a piece dropped mid-line cannot be re-joined at all.
      memcpy(this->tx_pending_, text, len);
      this->tx_pending_len_ = len;
      return;
    }
    this->note_tx_drop_();
    return;
  }
  this->link_.queue(reinterpret_cast<const uint8_t *>(text), len);
}

void GCodeStreamer::note_tx_drop_() {
  // tx_free() is 0 on a link that just dropped; that is not an overflow.
  if (this->link_.connected() && !this->tx_drop_logged_) {
    this->tx_drop_logged_ = true;
    ESP_LOGW(TAG, "TX buffer full, dropping client output");
  }
}

void GCodeStreamer::loop() {
  this->loops_++;
  // link_was_up_ holds the accept until the previous peer's edge has run.
  this->listener_.poll(this->link_, !this->link_was_up_);
  if (this->link_.connected() != this->link_was_up_) {
    this->sync_link_();
  }
  if (this->link_was_up_ && (this->rx_pending_ || this->link_.ready())) {
    this->read_from_client_();
  }
  // The serial side runs without a client: the reset lines queued by a dropped
  // peer still have to reach the printer.
  this->read_from_serial_();
  this->write_to_serial_();
  this->process_tcp_buffer_();
  // A piece that ran out of room goes back before the buffer is handed to the stack, so a
  // held tail piece does not wait for some later write to carry it out.
  this->flush_pending_();
  this->link_.flush_tx();
}

void GCodeStreamer::read_from_serial_() {
  const uint32_t now = App.get_loop_component_start_time();
  while (this->available() > 0) {
    const int b = this->read();
    if (b < 0) {
      break;
    }
    if (b == '\n') {
      this->end_serial_line_();
      // Only a real end of line starts a new one: the piece being filled next holds
      // the line head again.
      this->serial_line_first_piece_ = true;
      this->serial_line_start_ = now;
    } else if (this->serial_line_len_ < MAX_SERIAL_LINE_LENGTH) {
      if (this->serial_line_len_ == 0) {
        this->serial_line_start_ = now;
      }
      // A 0x00 from the printer is stored as a byte here, but it ends the piece for every
      // relay and snprintf after it, so the bytes behind it are dropped in silence.
      this->serial_line_[this->serial_line_len_++] = static_cast<char>(b);
    } else {
      // 95 characters are buffered and another byte follows, so the line is longer than one
      // piece: hand the full piece over and start the next one. Only the first piece holds
      // the real line head, so the pieces behind it are relayed without parsing.
      this->serial_line_[MAX_SERIAL_LINE_LENGTH] = '\0';
      this->dispatch_serial_line_(this->serial_line_, this->serial_line_first_piece_);
      this->serial_line_first_piece_ = false;
      this->serial_line_len_ = 0;
      this->serial_line_start_ = now;
      this->serial_line_[this->serial_line_len_++] = static_cast<char>(b);
    }
  }
  if (this->serial_line_len_ > 0 && now - this->serial_line_start_ >= READ_TIMEOUT_MS) {
    // Dead air, not an end of line: the printer may still be streaming one line slowly,
    // so what follows stays a continuation piece.
    this->end_serial_line_();
    this->serial_line_start_ = now;
  }
}

void GCodeStreamer::end_serial_line_() {
  this->serial_line_[this->serial_line_len_] = '\0';
  this->dispatch_serial_line_(this->serial_line_, this->serial_line_first_piece_);
  if (!this->serial_line_first_piece_) {
    // Once per split line, not per piece: a flood of long answers stays quiet.
    ESP_LOGW(TAG, "Serial line longer than %zu chars, split into pieces", MAX_SERIAL_LINE_LENGTH);
  }
  this->serial_line_len_ = 0;
}

void GCodeStreamer::dispatch_serial_line_(const char *line, bool first) {
  // Stamp before relaying: relay_serial_in_ prints last_recv_serial_, so take the tick here
  // and a line is stamped with its own arrival time. A split line is relayed across one loop
  // tick, so every piece of it shares this stamp.
  const uint32_t now = App.get_loop_component_start_time();
  this->last_recv_serial_ = now;
  if (this->relay_serial_in_flag_) {
    this->relay_serial_in_(line);
  } else if (!this->quiet_flag_) {
    this->serial_in_(line);
  }
  if (!first) {
    // A continuation piece is not a protocol line: a long answer that happens to break
    // where 'Resend: 42' starts has to reach the client without moving line_number_ or
    // re-arming a send, so only the piece holding the real line head is parsed.
    // ponytail: the client re-joins pieces by concatenation and cannot tell a break from a
    // real line end; add a continuation marker if a client ever needs exact reassembly.
    return;
  }
  if (starts_with(line, "ok")) {
    this->ready_to_send_flag_ = true;
    this->optimistic_resends_ = 0;
    this->status_clear_warning();
  } else if (starts_with(line, "echo:busy:") || starts_with(line, "wait")) {
    // Both say the line was accepted and the printer is still working: give it more
    // time; re-sending would run the move twice. Marlin's planner sends
    // "echo:busy:" and "wait:busy: processing" about every two seconds when full.
    this->printer_timeout_ = now + this->printer_timeout_ms_;
  } else if (starts_with(line, "Resend:")) {
    auto parsed = parse_trailing_uint(line);
    if (parsed) {
      this->line_number_ = *parsed;
      ESP_LOGI(TAG, "Resend with line number: %" PRIu32, this->line_number_);
    } else {
      ESP_LOGW(TAG, "Resend failed to parse line number: %s", line);
    }
    // Marlin pairs each error line with its own 'Resend:'. Gating only the Error
    // branches leaves this branch re-arming the resend every cycle, so the cap is
    // bypassed and the wedge frame floods. Share the one error_resends_ counter: a
    // 'Resend:' past the budget must not re-arm. The Error branch logged the drop.
    // Nothing may be re-sent before a line went out: a 'Resend:' left over from an
    // earlier session would frame the line_to_send_ placeholder.
    if (this->line_sent_ && this->error_resends_ <= MAX_ERROR_RESENDS) {
      this->resend_last_line_flag_ = true;
    }
  } else if (starts_with(line, "Error")) {
    ESP_LOGW(TAG, "%s", line);
    if (starts_with(line, "Error:checksum")) {
      auto parsed = parse_trailing_uint(line);
      if (parsed) {
        this->line_number_ = *parsed + 1;
      }
      if (++this->error_resends_ > MAX_ERROR_RESENDS) {
        ESP_LOGW(TAG, "Dropped line after %" PRIu8 " checksum errors: %s", MAX_ERROR_RESENDS, this->line_to_send_);
      } else {
        this->resend_last_line_flag_ = true;
        ESP_LOGW(TAG, "Resend after checksum mismatch: %s", this->line_to_send_);
      }
    } else if (starts_with(line, "Error:Line")) {
      auto parsed = parse_trailing_uint(line);
      if (parsed) {
        this->line_number_ = *parsed + 1;
      }
      if (++this->error_resends_ > MAX_ERROR_RESENDS) {
        ESP_LOGW(TAG, "Dropped line after %" PRIu8 " line number errors: %s", MAX_ERROR_RESENDS, this->line_to_send_);
      } else {
        this->resend_last_line_flag_ = true;
        this->ready_to_send_flag_ = true;
        this->printer_timeout_ = now + this->printer_timeout_ms_;
        ESP_LOGW(TAG, "Resend after line number mismatch: %s", this->line_to_send_);
      }
    }
  }
}

void GCodeStreamer::serial_in_(const char *line) {
  if (this->link_was_up_) {
    char to_send[MAX_SERIAL_LINE_LENGTH + 2];
    snprintf(to_send, sizeof(to_send), "%s\n", line);
    this->write_to_client_(to_send);
  }
}

void GCodeStreamer::relay_serial_in_(const char *line) {
  if (this->link_was_up_) {
    char to_send[MAX_SERIAL_LINE_LENGTH + 2 + 10 + 6];
    snprintf(to_send, sizeof(to_send), "%" PRIu32 " recv %s\n", this->last_recv_serial_, line);
    this->write_to_client_(to_send);
    this->serial_in_(line);
  }
}

void GCodeStreamer::relay_serial_out_(const char *line) {
  if (this->link_was_up_) {
    char to_send[MAX_SENT_LINE_LENGTH + 10 + 6];
    snprintf(to_send, sizeof(to_send), "%" PRIu32 " send %s\n", this->last_send_serial_, line);
    this->write_to_client_(to_send);
  }
}

void GCodeStreamer::run_debug_() {
  if (this->link_was_up_) {
    char to_send[170];
    snprintf(to_send, sizeof(to_send),
             "%" PRIu32 " dbug bs %zu qs %zu fh %" PRIu32 " l# %" PRIu32 " lc %" PRIu32 " rs %" PRIu32 " ss %" PRIu32
             " rt %" PRIu32 "\n",
             App.get_loop_component_start_time(), this->rx_len_, this->queue_count_,
             static_cast<uint32_t>(RAMAllocator<uint8_t>().get_free_heap_size()), this->line_number_, this->loops_,
             this->last_recv_serial_, this->last_send_serial_, this->last_recv_tcp_);
    this->write_to_client_(to_send);
  }
  this->loops_ = 0;
}

void GCodeStreamer::run_maintenance_() {
  if (this->link_was_up_) {
    const uint32_t now = App.get_loop_component_start_time();
    if (this->is_queue_empty_()) {
      if (now - this->last_recv_tcp_ > TCP_IDLE_TIME_MS) {
        if (this->no_exit_flag_) {
          return;
        }
        this->write_to_client_("Close idle connection\n");
        this->link_.flush_tx();
        this->link_.close();
        ESP_LOGI(TAG, "Close idle connection");
      }
    } else if (this->optimistic_resends_ >= MAX_OPTIMISTIC_RESENDS) {
      this->write_to_client_("Printer off-line, close connection\n");
      this->link_.flush_tx();
      this->link_.close();
      this->status_set_warning(LOG_STR("Printer stopped answering"));
      ESP_LOGI(TAG, "Printer off-line, close connection");
    }
  }
}

void GCodeStreamer::process_tcp_buffer_() {
  if (this->rx_full_flag_) {
    this->rx_full_flag_ = false;
    this->rx_len_ = 0;
    ESP_LOGE(TAG, "RX buffer full");
    if (this->link_was_up_) {
      this->write_to_client_("RX buffer full\n");
      this->link_.flush_tx();
      this->link_.close();
    }
    this->status_set_warning(LOG_STR("Client data overflowed the buffer"));
    return;
  }
  if (this->line_too_long_flag_) {
    this->line_too_long_flag_ = false;
    ESP_LOGW(TAG, "Line too long");
    if (this->link_was_up_) {
      this->write_to_client_("Line too long\n");
      if (!this->line_warn_only_flag_) {
        this->link_.flush_tx();
        this->link_.close();
      }
    }
    this->status_set_warning(LOG_STR("Client line too long"));
    return;
  }
  if (this->rx_len_ == 0) {
    return;
  }
  const char *begin = this->rx_buf_;
  const char *end = begin + this->rx_len_;
  const char *it_line = std::find(begin, end, '\n');
  if (it_line == end) {
    if (this->rx_len_ >= RX_CAPACITY) {
      this->rx_full_flag_ = true;
    }
    return;
  }
  if (this->is_queue_full_()) {
    return;
  }

  const size_t line_len = static_cast<size_t>(it_line - this->rx_buf_);
  if (line_len > MAX_COMMAND_LENGTH) {
    if (this->line_warn_only_flag_) {
      // Drop the line here, where its newline is known; the flag branch on the
      // next pass only warns, and the bytes behind it parse normally.
      const size_t consumed = line_len + 1;
      memmove(this->rx_buf_, it_line + 1, this->rx_len_ - consumed);
      this->rx_len_ -= consumed;
    }
    this->line_too_long_flag_ = true;
    return;
  }

  // One trailing CR is not part of the line; a CR, TAB or NUL inside it is dropped below.
  const size_t line_end = line_len - (line_len > 0 && this->rx_buf_[line_len - 1] == '\r');
  // A client's own checksum is a cut: the last '*' whose tail is 1-3 hex digits.
  // Any other '*' is ordinary text and survives; send_line_() frames the body with
  // a checksum of its own.
  size_t cut = line_end;
  while (cut > 0 && line_end - cut < 3 && parse_hex_char(this->rx_buf_[cut - 1]) != INVALID_HEX_CHAR) {
    cut--;
  }
  const size_t body_len = cut < line_end && cut > 0 && this->rx_buf_[cut - 1] == '*' ? cut - 1 : line_end;
  // The command word opens the line, behind blanks and the line number a client such as
  // OctoPrint puts there. Every scan stops at line_end: rx_buf_ has no NUL to stop it.
  size_t word = 0;
  while (word < line_end && (this->rx_buf_[word] == ' ' || this->rx_buf_[word] == '\t'))
    word++;
  size_t command = word;
  if (command < line_end && (this->rx_buf_[command] == 'N' || this->rx_buf_[command] == 'n')) {
    command++;
    while (command < line_end && this->rx_buf_[command] >= '0' && this->rx_buf_[command] <= '9')
      command++;
    while (command < line_end && (this->rx_buf_[command] == ' ' || this->rx_buf_[command] == '\t'))
      command++;
  }
  // M117/M118 carry display text, so only the command word is uppercased and the text
  // after it is copied as the client typed it.
  const bool message = command + 4 <= body_len && (strncasecmp(this->rx_buf_ + command, "M117", 4) == 0 ||
                                                   strncasecmp(this->rx_buf_ + command, "M118", 4) == 0);
  const size_t upper_len = message ? command + 4 : body_len;
  // Control keywords are matched with their blanks skipped, as before, so a line whose
  // first non-blank byte is ';' is copied without them ("; DEBUG" is ";DEBUG"). A line of
  // only blanks carries no command, so its blanks go too and nothing is queued.
  const bool drop_blanks = word == line_end || this->rx_buf_[word] == ';';

  char line[MAX_COMMAND_LENGTH + 1];
  size_t j = 0;
  for (size_t i = 0; i < body_len; i++) {
    const char c = this->rx_buf_[i];
    if (c == '\r' || c == '\t' || c == '\0' || (drop_blanks && c == ' ')) {
      continue;
    }
    line[j++] = (i < upper_len && c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
  }
  line[j] = '\0';

  const size_t consumed = line_len + 1;
  memmove(this->rx_buf_, it_line + 1, this->rx_len_ - consumed);
  this->rx_len_ -= consumed;

  if (j == 0) {
    return;
  }

  if (line[0] == ';') {
    if (starts_with(line, ";RELAYIN")) {
      this->relay_serial_in_flag_ = true;
    } else if (starts_with(line, ";RELAYOUT")) {
      this->relay_serial_out_flag_ = true;
    } else if (starts_with(line, ";DEBUG")) {
      this->loops_ = 0;
      this->debug_enabled_ = true;
    } else if (starts_with(line, ";QUIET")) {
      this->quiet_flag_ = true;
    } else if (starts_with(line, ";EXIT")) {
      if (this->link_was_up_) {
        this->write_to_client_("Bye Bye\n");
        this->link_.flush_tx();
        this->link_.close();
      }
    } else if (starts_with(line, ";NORELAYIN")) {
      this->relay_serial_in_flag_ = false;
    } else if (starts_with(line, ";NORELAYOUT")) {
      this->relay_serial_out_flag_ = false;
    } else if (starts_with(line, ";NODEBUG")) {
      this->debug_enabled_ = false;
    } else if (starts_with(line, ";NOQUIET")) {
      this->quiet_flag_ = false;
    } else if (starts_with(line, ";NOEXIT")) {
      this->no_exit_flag_ = true;
    } else if (starts_with(line, ";LLWARNONLY")) {
      this->line_warn_only_flag_ = true;
    } else if (starts_with(line, ";NOLLWARNONLY")) {
      this->line_warn_only_flag_ = false;
    }
    return;
  }

  // A ';' that is not a control keyword starts a comment, which the printer would
  // otherwise run as text. An M117/M118 message containing ';' is cut like any other.
  const char *it_comment = static_cast<const char *>(memchr(line, ';', j));
  if (it_comment != nullptr) {
    line[it_comment - line] = '\0';
  }
  this->queue_push_(line);
}

void GCodeStreamer::write_to_serial_() {
  const uint32_t now = App.get_loop_component_start_time();
  if (this->ready_to_send_flag_) {
    if (this->resend_last_line_flag_) {
      this->send_line_();
    } else if (!this->is_queue_empty_()) {
      const char *front = this->queue_front_();
      memcpy(this->line_to_send_, front, strlen(front) + 1);
      this->queue_pop_();
      this->error_resends_ = 0;
      this->send_line_();
    }
  } else if (static_cast<int32_t>(now - this->printer_timeout_) > 0 &&
             this->optimistic_resends_ < MAX_OPTIMISTIC_RESENDS) {
    this->ready_to_send_flag_ = true;
    this->resend_last_line_flag_ = true;
    if (this->line_number_ > 0) {
      this->line_number_--;
    }
    ESP_LOGW(TAG, "Optimistic resend after timeout: %s", this->line_to_send_);
    this->optimistic_resends_++;
  }
}

void GCodeStreamer::send_line_() {
  const uint32_t now = App.get_loop_component_start_time();
  char line_send[MAX_SENT_LINE_LENGTH];
  snprintf(line_send, sizeof(line_send), "N%" PRIu32 "%s", this->line_number_, this->line_to_send_);
  snprintf(line_send + strlen(line_send), sizeof(line_send) - strlen(line_send), "*%u",
           (unsigned) checksum_line(line_send));
  this->write_str(line_send);
  this->write_byte('\n');
  // The one point where a frame leaves; what makes a 'Resend:' worth acting on.
  this->line_sent_ = true;
  this->last_send_serial_ = now;
  this->printer_timeout_ = now + this->printer_timeout_ms_;
  if (this->relay_serial_out_flag_) {
    this->relay_serial_out_(line_send);
  }
  this->resend_last_line_flag_ = false;
  this->ready_to_send_flag_ = false;
  this->line_number_++;
}

void GCodeStreamer::reset_state_() {
  this->flush();

  this->line_to_send_[0] = '\n';
  this->line_to_send_[1] = '\0';
  this->ready_to_send_flag_ = true;
  this->resend_last_line_flag_ = false;
  this->relay_serial_in_flag_ = false;
  this->relay_serial_out_flag_ = false;
  this->quiet_flag_ = false;
  this->no_exit_flag_ = false;
  this->debug_enabled_ = false;
  this->optimistic_resends_ = 0;
  this->error_resends_ = 0;
  this->line_sent_ = false;

  this->queue_head_ = 0;
  this->queue_tail_ = 0;
  this->queue_count_ = 0;
  this->serial_line_len_ = 0;
  this->serial_line_first_piece_ = true;
  this->line_number_ = 0;
  this->queue_push_("M110");
}

void GCodeStreamer::queue_gcode_(const char *const *lines, size_t count) {
  for (size_t i = 0; i < count; i++) {
    this->queue_push_(lines[i]);
  }
}

void GCodeStreamer::queue_push_(const char *line) {
  if (this->queue_count_ >= BUFFER_SIZE) {
    return;
  }
  const size_t len = std::min(strlen(line), MAX_COMMAND_LENGTH);
  memcpy(this->queue_[this->queue_tail_].text.data(), line, len + 1);
  if (++this->queue_tail_ == BUFFER_SIZE) {
    this->queue_tail_ = 0;
  }
  this->queue_count_++;
}

bool GCodeStreamer::is_queue_empty_() const { return this->queue_count_ == 0; }

bool GCodeStreamer::is_queue_full_() const { return this->queue_count_ >= BUFFER_SIZE; }

const char *GCodeStreamer::queue_front_() const { return this->queue_[this->queue_head_].text.data(); }

void GCodeStreamer::queue_pop_() {
  if (++this->queue_head_ == BUFFER_SIZE) {
    this->queue_head_ = 0;
  }
  this->queue_count_--;
}

void GCodeStreamer::dump_config() {
  ESP_LOGCONFIG(TAG, "GCodeStreamer:");
  ESP_LOGCONFIG(TAG, "  TCP Port: %u", this->link_.port());
  // One line per allowed network; nothing when the port is open to every peer.
  this->listener_.dump_config();
  ESP_LOGCONFIG(TAG, "  Buffer up to %u lines", BUFFER_SIZE);
  ESP_LOGCONFIG(TAG, "  Printer timeout: %" PRIu32 " ms", this->printer_timeout_ms_);
}

void GCodeStreamer::on_shutdown() {
  // The scheduler outlives the component here, so its two repeating items have to be
  // given back; a callback must not run against a component that is going away.
  this->cancel_interval(MAINTENANCE_INTERVAL_ID);
  this->cancel_interval(DEBUG_INTERVAL_ID);
  if (this->link_was_up_) {
    this->write_to_client_("GCodeStreamer shutdown\n");
    this->link_.flush_tx();
    this->link_.close();
  }
  this->listener_.close();
}

}  // namespace esphome::gcodestreamer
