#include "modbus_register.h"
#include "esphome/core/log.h"
#include <algorithm>
#include <cmath>   // for isnan
#include <cstdio>
#include <string>


namespace esphome {
namespace modbus_register {

static const char *const TAG = "modbus_register";

/* ===================== Slave health tuning ===================== */
static constexpr uint32_t SLAVE_MAX_CONSEC_ERRORS = 10;				// ausschalten nach anzahl folgender fehler
static constexpr uint32_t SLAVE_RETRY_INTERVAL_MS = 60000;   		// neuer versuch nach 60s slave wieder zu aktivieren
static constexpr uint32_t SLAVE_TIMEOUT_MS = 120000;         		// 2min
static constexpr uint32_t SLAVE_STARTUP_GRACE_MS = 15000;  			// 15s

/* ===================== static instance dispatch ===================== */
ModbusRegister *ModbusRegister::instances_[ModbusRegister::MAX_INSTANCES] = {nullptr};
uint8_t ModbusRegister::instance_count_ = 0;

/* ===================== helpers ===================== */
static ServerDef *get_or_create_server(std::vector<ServerDef> &servers, uint8_t sid) {
  for (auto &s : servers) {
    if (s.server_id == sid) return &s;
  }
  servers.push_back(ServerDef{sid});
  return &servers.back();
}

std::string ModbusRegister::fmt(float value, const char *unit, int8_t decimals) const {
  if (std::isnan(value)) return "n/a";

  if (decimals < 0) decimals = 0;
  if (decimals > 6) decimals = 6;

  char numfmt[8];
  snprintf(numfmt, sizeof(numfmt), "%%.%df", (int)decimals);

  char num[24];
  snprintf(num, sizeof(num), numfmt, value);

  if (unit == nullptr || unit[0] == '\0') {
    return std::string(num);
  }

  char out[32];
  snprintf(out, sizeof(out), "%s %s", num, unit);
  return std::string(out);
}
std::string ModbusRegister::fmt(uint32_t value, const char *unit, int8_t decimals) const {
  (void)decimals;  // ignored for integers

  char out[32];
  if (unit == nullptr || unit[0] == '\0') {
    snprintf(out, sizeof(out), "%lu", (unsigned long)value);
  } else {
    snprintf(out, sizeof(out), "%lu %s", (unsigned long)value, unit);
  }
  return std::string(out);
}
std::string ModbusRegister::fmt(int32_t value, const char *unit, int8_t decimals) const {
  (void)decimals;  // ignored for integers

  char out[32];
  if (unit == nullptr || unit[0] == '\0') {
    snprintf(out, sizeof(out), "%ld", (long)value);
  } else {
    snprintf(out, sizeof(out), "%ld %s", (long)value, unit);
  }
  return std::string(out);
}
std::string ModbusRegister::fmt(uint16_t value, const char *unit, int8_t decimals) const {
  (void)decimals;  // ignored for integers
  return this->fmt((uint32_t) value, unit, 0);
}
std::string ModbusRegister::fmt(int16_t value, const char *unit, int8_t decimals) const {
  (void)decimals;  // ignored for integers
  return this->fmt((int32_t) value, unit, 0);
}
static std::string format_runtime_dhms_(uint32_t seconds, bool with_seconds = false) {
  uint32_t days = seconds / 86400UL;
  uint32_t hours = (seconds / 3600UL) % 24UL;
  uint32_t minutes = (seconds / 60UL) % 60UL;
  uint32_t secs = seconds % 60UL;

  char buf[32];
  if (with_seconds) {
    snprintf(buf, sizeof(buf), "%3lud %02luh %02lum %02lus",
             (unsigned long)days,
             (unsigned long)hours,
             (unsigned long)minutes,
             (unsigned long)secs);
  } else {
    snprintf(buf, sizeof(buf), "%3lud %02luh %02lum",
             (unsigned long)days,
             (unsigned long)hours,
             (unsigned long)minutes);
  }
  return std::string(buf);
}
static std::string format_version_(uint32_t x) {
  uint8_t maj = x / 1000;
  uint8_t sub = (x / 100) % 10;
  uint8_t rev = x % 100;

  char version[16];
  snprintf(version, sizeof(version), "%u.%u.%u", maj, sub, rev);
  return std::string(version);
}
static std::string format_rpm_str_(float rpm, uint8_t decimals, bool with_unit) {
  char fmt[8];
  // fmt wie "%.1f" oder "%.0f"
  snprintf(fmt, sizeof(fmt), "%%.%uf", (unsigned)decimals);

  char buf[32];
  if (with_unit) {
    // z.B. "3573.9 rpm"
    char num[16];
    snprintf(num, sizeof(num), fmt, rpm);
    snprintf(buf, sizeof(buf), "%s rpm", num);
  } else {
    snprintf(buf, sizeof(buf), fmt, rpm);
  }
  return std::string(buf);
}

// ensure slave map covers [start .. start+count-1]
static void ensure_map_range(ServerDef &srv, uint16_t start, uint16_t count) {
  uint16_t new_base = start;
  uint16_t new_end  = start + count - 1;

  if (srv.reg_size == 0) {
    srv.reg_base = new_base;
    srv.reg_size = (new_end - new_base) + 1;
    srv.raw.assign(srv.reg_size, 0);
    srv.ts.assign(srv.reg_size, 0);							// 0 = never
    srv.valid.assign(srv.reg_size, 0);						// authoritative flag
    srv.fc_map.assign(srv.reg_size, 0);
    return;
  }

  uint16_t old_base = srv.reg_base;
  uint16_t old_end  = srv.reg_base + srv.reg_size - 1;

  if (new_base > old_base) new_base = old_base;
  if (new_end  < old_end)  new_end  = old_end;

  uint16_t new_size = (new_end - new_base) + 1;
  if (new_base == old_base && new_size == srv.reg_size) return;

  std::vector<uint16_t> new_raw(new_size, 0);
  std::vector<uint32_t> new_ts(new_size, 0);
  std::vector<uint8_t>  new_valid(new_size, 0);
  std::vector<uint8_t>  new_fc(new_size, 0);

  uint16_t shift = old_base - new_base;
  for (uint16_t i = 0; i < srv.reg_size; i++) {
    uint16_t ni = i + shift;
    new_raw[ni] = srv.raw[i];
    new_ts[ni] = srv.ts[i];
    new_valid[ni] = srv.valid[i];
    new_fc[ni] = srv.fc_map[i];
  }

  srv.reg_base = new_base;
  srv.reg_size = new_size;
  srv.raw.swap(new_raw);
  srv.ts.swap(new_ts);
  srv.valid.swap(new_valid);
  srv.fc_map.swap(new_fc);
}

const char *ModbusRegister::fc_to_str_(uint8_t fc) const {
  switch (fc) {
    case 3: return "HOLD";
    case 4: return "INPT";
    default: return "FC??";
  }
}

const char *ModbusRegister::get_slave_disable_reason(uint8_t sid) const {
  for (auto &srv : server_) {
    if (srv.server_id != sid) continue;

    switch (srv.disable_reason) {
      case SlaveDisableReason::NONE: return "none";
      case SlaveDisableReason::MANUAL: return "manual";
      case SlaveDisableReason::ERROR_THRESHOLD: return "error";
      case SlaveDisableReason::TIMEOUT: return "timeout";
      case SlaveDisableReason::NO_RESPONSE: return "no_response";
      default: return "unknown";
    }
  }
  return "unknown";
}

static void format_interval_short(uint32_t ms, char *out, size_t out_len) {
  if (ms == 0) { snprintf(out, out_len, "once"); return; }
  if (ms == INTERVAL_REALTIME) { snprintf(out, out_len, "realtime"); return; }
  if (ms % 1000UL == 0) snprintf(out, out_len, "%lus", (unsigned long)(ms / 1000UL));
  else snprintf(out, out_len, "%lums", (unsigned long)ms);
}

static void format_age(uint32_t age_ms, char *out, size_t out_len) {
  if (age_ms < 1000) snprintf(out, out_len, "%lums", (unsigned long)age_ms);
  else snprintf(out, out_len, "%.1fs", age_ms / 1000.0f);
}

/* ===================== dispatch ===================== */
void ModbusRegister::on_data_dispatch_(ModbusMessage msg, uint32_t token) {
  uint8_t inst = (token >> 28) & 0x0F;
  uint32_t token_low = token & 0x0FFFFFFF;
  if (inst < MAX_INSTANCES && instances_[inst]) {
    instances_[inst]->handle_data_(msg, token_low);
  }
}

void ModbusRegister::on_error_dispatch_(Error error, uint32_t token) {
  uint8_t inst = (token >> 28) & 0x0F;
  uint32_t token_low = token & 0x0FFFFFFF;
  if (inst < MAX_INSTANCES && instances_[inst]) {
    instances_[inst]->handle_error_(error, token_low);
  }
}

/* ===================== setup ===================== */
void ModbusRegister::setup() {
  ESP_LOGI(TAG, "[Bus%u %s] version=%s setup start", inst_id_, bus_name(), MODBUS_REGISTER_VERSION);
  uint32_t user_interval = bus_delay_us_;							// set delays from yaml

  inst_id_ = instance_count_++;
  if (inst_id_ < MAX_INSTANCES) instances_[inst_id_] = this;

  mb_ = std::make_unique<ModbusClientRTU>(rts_pin_);
  mb_->onDataHandler(&ModbusRegister::on_data_dispatch_);
  mb_->onErrorHandler(&ModbusRegister::on_error_dispatch_);
  //mb_->begin(stream_, expected_baudrate_);
  mb_->begin(stream_, expected_baudrate_, 1, user_interval); 		// task auf core1, userInterval = busdelay im micro seconds
  mb_->setTimeout(bus_timeout_ms_);   								// set delays from yaml

  ESP_LOGI(TAG, "[Bus%u %s] started (inst_id=%u)", inst_id_, bus_name(), inst_id_);

  log_stats_table_(millis());
  last_stats_log_ = millis();
}

/* ===================== config ===================== */
void ModbusRegister::add_register_block(uint8_t server_id,
                                        uint8_t function,
                                        uint16_t start,
                                        uint16_t count,
                                        uint32_t interval_ms) {
  auto *srv = get_or_create_server(server_, server_id);

  ensure_map_range(*srv, start, count);

  for (uint16_t i = 0; i < count; i++) {
    uint16_t addr = start + i;
    uint16_t idx = addr - srv->reg_base;
    if (idx < srv->reg_size) {
      srv->fc_map[idx] = function;
    }
  }

  RegisterBlockDef blk;
  blk.start = start;
  blk.count = count;
  blk.function = function;
  blk.interval_ms = interval_ms;

  srv->registers.push_back(std::move(blk));
}

/* ===================== send ===================== */
bool ModbusRegister::send_request_(ServerDef &srv, RegisterBlockDef &reg, uint32_t now) {
  if (!mb_) return false;
  if (mb_->pendingRequests() > 0) return false;

  uint16_t remaining = reg.count - reg.next_offset;
  if (remaining == 0) {
    reg.next_offset = 0;
    remaining = reg.count;
  }

  uint16_t chunk = remaining;
  if (chunk > max_regs_per_request_) chunk = max_regs_per_request_;
  uint16_t req_start = reg.start + reg.next_offset;


  // ---- Slave-ID-Switch-Delay ----
  if (bus_idswitch_delay_ms_ > 0 &&
      last_tx_sid_ != 0 &&
      last_tx_sid_ != srv.server_id) {
    if (millis() < next_allowed_tx_) {
      return false;
    }
    next_allowed_tx_ = millis() + bus_idswitch_delay_ms_;
  }

  uint32_t token = ((uint32_t) inst_id_ << 28) | (seq_++ & 0x0FFFFFFF);
  Error err = mb_->addRequest(token, srv.server_id, reg.function, req_start, chunk);
  if (err != SUCCESS) {
    reg.error_count++;
    srv.error_count++;
    ModbusError me(err);
    ESP_LOGW(TAG, "[Bus%u %s] enqueue failed sid=%u fc=%u start=%u cnt=%u (%s)",
             inst_id_, bus_name(), srv.server_id, reg.function, req_start, chunk, (const char *) me);
    return false;
  }

  // ---- cycle accounting (READ scheduling) ----
  this->cycle_on_request_(srv.server_id, now);

  srv.last_tx_ms = now;											// ---- Busy timing start markers ----
  bus_last_tx_ms_ = now;										// ---- Busy timing start markers ----

  last_req_sid_ = srv.server_id;
  last_req_fc_  = reg.function;
  last_req_block_start_ = reg.start;
  last_req_offset_      = reg.next_offset;
  last_req_count_       = chunk;
  last_req_start_       = req_start;

  last_tx_sid_ = srv.server_id;									// Slave-ID-Switch-Delay
  next_allowed_tx_ = millis();									// Slave-ID-Switch-Delay optional: zusätzlicher globaler Schutz
  
  reg.request_count++;
  srv.request_count++;
  srv.req_in_window++;
  if (srv.req_window_start == 0) srv.req_window_start = now;	// slave rpm
  bus_request_count_++;
  bus_req_in_window_++;
  if (bus_req_window_start_ == 0) bus_req_window_start_ = now;	// bus rpm


  return true;
}

// ---- Busy accounting helper: add elapsed time since last tx ----
void ModbusRegister::account_busy_(uint8_t sid, uint32_t now, bool /*is_error*/) {
  // bus
  if (bus_last_tx_ms_ > 0 && now >= bus_last_tx_ms_) {
    uint32_t dt = now - bus_last_tx_ms_;
    bus_busy_total_ms_ += dt;
    bus_busy_window_ms_ += dt;
  }
  // slave
  for (auto &srv : server_) {
    if (srv.server_id != sid) continue;
    if (srv.last_tx_ms > 0 && now >= srv.last_tx_ms) {
      uint32_t dt = now - srv.last_tx_ms;
      srv.busy_total_ms += dt;
      srv.busy_window_ms += dt;
    }
    break;
  }
}


/* ===================== scheduler ===================== */
void ModbusRegister::loop() {
  if (!mb_) return;

  // ---- PRIORITY: pending writes ----
  if (write_state_ == WriteState::IDLE &&
      mb_->pendingRequests() == 0 &&
      !write_queue_.empty()) {

    auto pw = write_queue_.front();
    write_queue_.pop_front();

    ESP_LOGD(TAG, "[Bus%u %s] WRITE dequeued sid=%u addr=%u",
             inst_id_, bus_name(), pw.sid, pw.addr);

    // reuse existing write logic
    if (pw.values.size() == 1)
      this->write_register(pw.sid, pw.addr, pw.values[0]);
    else
      this->write_register(pw.sid, pw.addr, pw.values);

    return;
  }

  const uint32_t now = millis();

  // finalize cycle if all enabled slaves were served and bus is currently idle
  this->cycle_finalize_if_done_(now);

  /*
  // timeout detection (robust)
  for (auto &srv : server_) {
    if (!srv.enabled) continue;
    if (now < SLAVE_STARTUP_GRACE_MS) continue;

    // 🔒 WICHTIG: Timeout gilt nur für Slaves,
    // die mindestens einmal erfolgreich geantwortet haben
    if (srv.last_ok_rx == 0) continue;
  
    if (now - srv.last_ok_rx > SLAVE_TIMEOUT_MS) {
      srv.enabled = false;
      srv.disable_reason = SlaveDisableReason::TIMEOUT;
      srv.disabled_since = now;
  
      ESP_LOGE(TAG,
        "[Bus%u %s] DISABLED slave %u (TIMEOUT, last_ok=%us ago)",
        inst_id_,
        bus_name(),
        srv.server_id,
        (unsigned)((now - srv.last_ok_rx) / 1000));
    }
  } // end // timeout detection
  */

  // auto retry
  for (auto &srv : server_) {
    if (!srv.enabled &&
        (srv.disable_reason == SlaveDisableReason::ERROR_THRESHOLD ||  // auto retry nur errors und timeouts
         srv.disable_reason == SlaveDisableReason::TIMEOUT)) {

      if (now - srv.disabled_since >= SLAVE_RETRY_INTERVAL_MS) {
        ESP_LOGW(TAG, "[Bus%u %s] retrying slave %u", inst_id_, bus_name(), srv.server_id);
        srv.enabled = true;
        srv.disable_reason = SlaveDisableReason::NONE;
        srv.consecutive_errors = 0;
		srv.last_ok_rx = 0;												// verhindert sofortiges TIMEOUT beim nächsten loop()
		//refresh_registers(srv.server_id);								// optional: polling direkt wieder anwerfen
      }
    }
  }

  if (now - last_stats_log_ >= stats_log_interval_ms_) {
    last_stats_log_ = now;
    //log_stats_table_(now); // enables with HA button
    //log_all_registers_();
  }

  if (now - bus_req_window_start_ > 300000) {  							// reset bus requests/min after 5 min
    bus_req_window_start_ = now;
    bus_req_in_window_ = 0;
    bus_busy_window_ms_ = 0;
  }
  for (auto &srv : server_) {											// reset slave requests/min after 5 min
    if (srv.req_window_start > 0 && now - srv.req_window_start > 300000) {
      srv.req_window_start = now;
      srv.req_in_window = 0;
      srv.busy_window_ms = 0;
    }
  }

  // once + periodic
  for (auto &srv : server_) {
    if (!srv.enabled) continue;

    for (auto &reg : srv.registers) {
      if (reg.interval_ms == 0 && !reg.done_once) {
        if (send_request_(srv, reg, now)) return;
        if (send_request_(srv, reg, now)) {
          if (now - vv_last_log_ms_ >= vv_log_min_interval_ms_) {
            vv_last_log_ms_ = now;
            ESP_LOGVV(TAG, "[Bus%u %s] READ flow: slave=%u phase=once",
                      inst_id_, bus_name(), srv.server_id);
          }
          return;
        }
      }
      if (reg.interval_ms > 0 && reg.interval_ms < INTERVAL_REALTIME) {
        if (reg.next_offset != 0 ||
            now - reg.last_complete >= reg.interval_ms) {
          if (send_request_(srv, reg, now)) return;
          if (send_request_(srv, reg, now)) {
            if (now - vv_last_log_ms_ >= vv_log_min_interval_ms_) {
              vv_last_log_ms_ = now;
              ESP_LOGVV(TAG, "[Bus%u %s] READ flow: slave=%u phase=periodic",
                        inst_id_, bus_name(), srv.server_id);
            }
            return;
          }
        }
      }
    }
  } // end once + periodic

  // ---- ensure realtime cycle started ----
  bool any_realtime = false;
  for (auto &srv : server_) {
    for (auto &reg : srv.registers) {
      if (reg.interval_ms == INTERVAL_REALTIME) {
        any_realtime = true;
        break;
      }
    }
  }
  
  if (any_realtime && !realtime_cycle_active_) {
    realtime_cycle_active_ = true;
    realtime_cycle_start_ms_ = now;
    realtime_cycle_seq_++;
  
    for (auto &srv : server_) {
      srv.realtime_active = true;
      srv.realtime_start_ms = now;
      srv.realtime_last_rx_ms = 0;
      srv.realtime_block_done = 0;

      srv.realtime_done.assign(srv.registers.size(), 0);
      srv.realtime_block_count = 0;

      for (auto &reg : srv.registers)
        if (reg.interval_ms == INTERVAL_REALTIME)
          srv.realtime_block_count++;
    }
  }

  // realtime scheduling (cycle-aware)
  for (auto &srv : server_) {
    if (!srv.enabled || !srv.realtime_active) continue;
  
    const size_t m = srv.registers.size();
    for (size_t i = 0; i < m; i++) {
      if (srv.realtime_done[i]) continue;
  
      auto &reg = srv.registers[i];
      if (reg.interval_ms != INTERVAL_REALTIME) continue;
  
      if (send_request_(srv, reg, now)) {
        // merken welcher Block gerade "in-flight" ist
        last_req_block_start_ = reg.start;
        last_req_fc_ = reg.function;
        last_req_sid_ = srv.server_id;
        last_req_offset_ = i;   // <-- MISSBRAUCHT hier bewusst als Block-Index
  
        return;
      }
    }
  } // end realtime

} // end loop

/* ===================== RX ===================== */
void ModbusRegister::handle_data_(ModbusMessage msg, uint32_t token_low) {
  const uint32_t now = millis();

  const uint8_t sid = msg.getServerID();
  const uint8_t fc  = msg.getFunctionCode();
  const Error err_in_msg = msg.getError();

  // ============================================================
  // 0) Exception / Error Response
  // ============================================================
  if (err_in_msg != SUCCESS) {
    this->cycle_on_rx_(sid, now);
    this->account_busy_(sid, now, true);

    for (auto &srv : server_) {
      if (srv.server_id != last_req_sid_) continue;

      srv.error_count++;
      srv.consecutive_errors++;

      if (srv.consecutive_errors >= SLAVE_MAX_CONSEC_ERRORS) {
        srv.enabled = false;
        srv.disable_reason = SlaveDisableReason::ERROR_THRESHOLD;
        srv.disabled_since = now;
        ESP_LOGE(TAG,
                 "[Bus%u %s] DISABLED slave %u (ERROR_THRESHOLD)",
                 inst_id_, bus_name(), srv.server_id);
      }
      break;
    }
    return;
  }

  // ============================================================
  // 1) Successful RX (common)
  // ============================================================
  this->cycle_on_rx_(sid, now);
  this->account_busy_(sid, now, false);

  const uint8_t *raw = msg.data();
  const uint16_t len = msg.size();

  // ============================================================
  // 2) WRITE ACK (FC06 / FC10)
  // ============================================================
  if (write_state_ == WriteState::WRITE_SENT) {
    if (sid != write_sid_ || fc != write_fc_) return;

    if (len < 6) {
      ESP_LOGW(TAG,
               "[Bus%u %s] WRITE ack too short len=%u",
               inst_id_, bus_name(), (unsigned)len);
      write_state_ = WriteState::IDLE;
      write_values_.clear();
      return;
    }

    uint16_t echo_addr = (uint16_t(raw[2]) << 8) | raw[3];
    if (echo_addr != write_addr_) {
      ESP_LOGW(TAG,
               "[Bus%u %s] WRITE ack addr mismatch got=%u expected=%u",
               inst_id_, bus_name(), echo_addr, write_addr_);
    }

    ESP_LOGI(TAG,
      "[Bus%u %s] WRITE ack sid=%u fc=%u addr=%u cnt=%u -> scheduling readback",
      inst_id_, bus_name(), sid, fc, write_addr_, write_count_);

    uint32_t token = ((uint32_t)inst_id_ << 28) | (seq_++ & 0x0FFFFFFF);
    Error err = mb_->addRequest(token,
                                write_sid_,
                                (uint8_t)ModbusFunctionCode::READ_HOLD_REGISTER,
                                write_addr_,
                                write_count_);

    if (err != SUCCESS) {
      ModbusError me(err);
      ESP_LOGE(TAG,
               "[Bus%u %s] READBACK enqueue failed sid=%u addr=%u (%s)",
               inst_id_, bus_name(), write_sid_, write_addr_, (const char *)me);
      write_state_ = WriteState::IDLE;
      write_values_.clear();
      return;
    }

    write_state_      = WriteState::READBACK_SENT;
    last_req_sid_     = write_sid_;
    last_req_fc_      = (uint8_t)ModbusFunctionCode::READ_HOLD_REGISTER;
    last_req_start_   = write_addr_;
    last_req_count_   = write_count_;

    this->cycle_on_request_(write_sid_, now);

    last_req_block_start_ = 0xFFFF;
    last_req_offset_      = 0;

    return;
  }

  // ============================================================
  // 3) Normal READ (FC03 / FC04)
  // ============================================================
  if (fc != (uint8_t)ModbusFunctionCode::READ_HOLD_REGISTER &&
      fc != (uint8_t)ModbusFunctionCode::READ_INPUT_REGISTER) {
    return;
  }

  if (sid != last_req_sid_ || fc != last_req_fc_) return;
  if (len < 3) return;

  const uint8_t byte_count = raw[2];
  const uint16_t expected_bytes = last_req_count_ * 2;
  if (byte_count != expected_bytes) return;
  if (len < (uint16_t)(3 + byte_count)) return;

  const uint8_t *payload = &raw[3];

  // ============================================================
  // 4) Update register map + realtime block completion
  // ============================================================
  for (auto &srv : server_) {
    if (srv.server_id != sid) continue;

    srv.read_count++;
    srv.last_ok_rx = now;
    srv.consecutive_errors = 0;

    for (uint16_t i = 0; i < last_req_count_; i++) {
      uint16_t addr = last_req_start_ + i;
      if (addr < srv.reg_base) continue;
      uint16_t idx = addr - srv.reg_base;
      if (idx >= srv.reg_size) continue;

      uint16_t w = (uint16_t(payload[i * 2]) << 8) | payload[i * 2 + 1];
      srv.raw[idx] = w;
      srv.ts[idx] = now;
      srv.valid[idx] = 1;
    }

    if (last_req_block_start_ != 0xFFFF) {
      for (auto &reg : srv.registers) {
        if (reg.start != last_req_block_start_ ||
            reg.function != last_req_fc_)
          continue;

        reg.update_count++;
        reg.next_offset = last_req_offset_ + last_req_count_;
        if (reg.next_offset >= reg.count) {
          reg.next_offset = 0;
          reg.last_complete = now;
          if (reg.interval_ms == 0) reg.done_once = true;
        }
        break;
      }
    }

    // ---- Realtime block completion ----
    if (srv.realtime_active) {
      size_t block_idx = last_req_offset_;   // bewusst Block‑Index

      if (block_idx < srv.registers.size() &&
          srv.registers[block_idx].interval_ms == INTERVAL_REALTIME &&
          block_idx < srv.realtime_done.size() &&
          !srv.realtime_done[block_idx]) {

        srv.realtime_done[block_idx] = 1;
        srv.realtime_block_done++;
        srv.realtime_last_rx_ms = now;
      }
    }

    break;  // srv gefunden
  }

  // ============================================================
  // 5) REALTIME cycle finalize (bus‑weit)
  // ============================================================
  if (realtime_cycle_active_) {
    bool all_done = true;
    uint32_t rt_end_ms = 0;

    for (auto &s : server_) {
      if (!s.realtime_active) continue;

      if (s.realtime_block_done < s.realtime_block_count) {
        all_done = false;
        break;
      }
      rt_end_ms = std::max(rt_end_ms, s.realtime_last_rx_ms);
    }

    if (all_done) {
      realtime_cycle_active_ = false;
      realtime_last_cycle_duration_ms_ =
          (rt_end_ms >= realtime_cycle_start_ms_)
            ? (rt_end_ms - realtime_cycle_start_ms_)
            : 0;

      realtime_cycle_seq_++;

      ESP_LOGVV(TAG,
        "[Bus%u %s] REALTIME-CYCLE end duration=%ums seq=%u",
        inst_id_, bus_name(),
        (unsigned)realtime_last_cycle_duration_ms_,
        (unsigned)realtime_cycle_seq_);

      for (auto &s : server_) {
        s.realtime_active = false;
        s.realtime_block_done = 0;
        s.realtime_done.clear();
      }
    }
  }

  // ============================================================
  // 6) WRITE‑READBACK verify (FIXED: verify against correct slave map)
  // ============================================================
  if (write_state_ == WriteState::READBACK_SENT &&
    sid == write_sid_ &&
    fc == (uint8_t) ModbusFunctionCode::READ_HOLD_REGISTER &&
    last_req_start_ == write_addr_ &&
    last_req_count_ == write_count_) {

    // Find the correct server map for this sid
    ServerDef *wsrv = nullptr;
    for (auto &s : server_) {
      if (s.server_id == sid) { wsrv = &s; break; }
    }

    if (wsrv == nullptr) {
    ESP_LOGE(TAG,
      "[Bus%u %s] WRITE verify failed: server map not found for sid=%u",
      inst_id_, bus_name(), sid);
    // still end write state to avoid deadlock
    write_state_ = WriteState::IDLE;
    write_values_.clear();
      return;
    }
  
    bool ok = true;
  
    for (uint16_t i = 0; i < write_count_; i++) {
      uint16_t addr = write_addr_ + i;
  
      if (addr < wsrv->reg_base) {
        ESP_LOGW(TAG,
          "[Bus%u %s] WRITE verify skip (addr below reg_base) sid=%u addr=%u base=%u",
          inst_id_, bus_name(), sid, addr, wsrv->reg_base);
        continue;
      }
  
      uint16_t idx = addr - wsrv->reg_base;
      if (idx >= wsrv->reg_size) {
        ESP_LOGW(TAG,
          "[Bus%u %s] WRITE verify skip (addr out of map) sid=%u addr=%u idx=%u size=%u",
          inst_id_, bus_name(), sid, addr, idx, wsrv->reg_size);
        continue;
      }
  
      uint16_t expected =
        (write_values_.size() == write_count_) ? write_values_[i]
                                              : (i == 0 ? write_value_ : 0);
  
      uint16_t got = wsrv->raw[idx];
  
      if (got != expected) {
        ESP_LOGE(TAG,
          "[Bus%u %s] WRITE verify mismatch sid=%u addr=%u wrote=%u read=%u",
          inst_id_, bus_name(), sid, addr, expected, got);
        ok = false;
      }
    }
  
    if (ok) {
      ESP_LOGI(TAG,
        "[Bus%u %s] WRITE verified sid=%u addr=%u cnt=%u",
        inst_id_, bus_name(), sid, write_addr_, write_count_);
    }
  
    write_state_ = WriteState::IDLE;
    write_values_.clear();
  }

} // end handle_data

/* ===================== TX ===================== */
bool ModbusRegister::write_register(uint8_t slave_id,			// write single register
                                    uint16_t addr,
                                    uint16_t value) {
  if (!mb_) return false;

  // If bus or write is busy → enqueue locally
  if (write_state_ != WriteState::IDLE || mb_->pendingRequests() > 0) {
    if (write_queue_.size() >= WRITE_QUEUE_MAX) {
      ESP_LOGW(TAG, "[Bus%u %s] WRITE queue full - drop sid=%u addr=%u",
               inst_id_, bus_name(), slave_id, addr);
      return false;
    }

    write_queue_.push_back({slave_id, addr, std::vector<uint16_t>{value}});
    ESP_LOGD(TAG,
             "[Bus%u %s] WRITE deferred sid=%u addr=%u q=%u (write_state=%u pending=%u)",
             inst_id_, bus_name(), slave_id, addr, (unsigned)write_queue_.size(),
             (unsigned)write_state_, (unsigned)mb_->pendingRequests());
    return true;
  }

  ESP_LOGD(TAG,
    "[Bus%u %s] attempt WRITE single Register sid=%u addr=%u value=%u",
    inst_id_, bus_name(), slave_id, addr, value);

  // Slave finden & Status prüfen
  for (auto &srv : server_) {
    if (srv.server_id != slave_id) continue;
	if (!srv.enabled) {
		ESP_LOGW(TAG,
		"[Bus%u %s] WRITE rejected sid=%u addr=%u value=%u (slave disabled: reason=%s)",
		inst_id_, bus_name(), slave_id, addr, value, get_slave_disable_reason(slave_id));
	return false;
	}

    uint32_t token = ((uint32_t) inst_id_ << 28) | (seq_++ & 0x0FFFFFFF);

    // FC06: Write Single Register
    Error err = mb_->addRequest(token,
                                slave_id,
                                (uint8_t)ModbusFunctionCode::WRITE_HOLD_REGISTER,
                                addr,
                                value);
    if (err != SUCCESS) {
      ModbusError me(err);
      ESP_LOGW(TAG,
        "[Bus%u %s] write enqueue failed sid=%u addr=%u (%s)",
        inst_id_, bus_name(), slave_id, addr, (const char*)me);
      return false;
    }

    // Write-Kontext merken
    write_state_  = WriteState::WRITE_SENT;
    write_sid_    = slave_id;
    write_addr_   = addr;
    write_value_  = value;
    write_fc_     = (uint8_t)ModbusFunctionCode::WRITE_HOLD_REGISTER;
    write_count_  = 1;

	// Für einheitliche Verify-Logik (wie bei FC16)
	write_values_.clear();
	write_values_.push_back(value);

    ESP_LOGI(TAG,
      "[Bus%u %s] WRITE queued sid=%u addr=%u value=%u",
      inst_id_, bus_name(), slave_id, addr, value);
	
	srv.write_count++;			// count slave write requests
	bus_request_count_++; 		// count bus write request as request
	bus_req_in_window_++;		// count bus write request as request
	if (bus_req_window_start_ == 0) bus_req_window_start_ = millis(); 	// count bus write request as request
	
    return true;
  }

  ESP_LOGW(TAG,
    "[Bus%u %s] WRITE rejected sid=%u addr=%u (slave not configured in server list)",
    inst_id_, bus_name(), slave_id, addr);
  return false;
}
bool ModbusRegister::write_register(uint8_t slave_id,			// write mulible registers
                                    uint16_t start_addr,
                                    const std::vector<uint16_t> &values) {
  if (!mb_) return false;
  if (values.empty()) return false;

  // If bus or write is busy → enqueue locally
  if (write_state_ != WriteState::IDLE || mb_->pendingRequests() > 0) {
    if (write_queue_.size() >= WRITE_QUEUE_MAX) {
      ESP_LOGW(TAG, "[Bus%u %s] WRITE queue full - drop sid=%u start_addr=%u",
               inst_id_, bus_name(), slave_id, start_addr);
      return false;
    }

    write_queue_.push_back({slave_id, start_addr, values});  // copies vector
    ESP_LOGD(TAG,
             "[Bus%u %s] WRITE deferred sid=%u start_addr=%u regs=%u q=%u (write_state=%u pending=%u)",
             inst_id_, bus_name(), slave_id, start_addr, (unsigned)values.size(),
             (unsigned)write_queue_.size(),
             (unsigned)write_state_, (unsigned)mb_->pendingRequests());
    return true;
  }

  if (values.empty()) return false;

  uint16_t qty = (uint16_t) values.size();
  uint16_t bc16 = qty * 2;										// Byte Count = Anzahl Register * 2 (FC16 PDU)
  uint8_t cnt8 = (bc16 > 255) ? 255 : (uint8_t) bc16;  			// mit max_regs_per_request_<=29 ist das immer safe

  ESP_LOGD(TAG,
    "[Bus%u %s] attempt WRITE multiple Register sid=%u start_addr=%u regs=%u bytes=%u",
    inst_id_, bus_name(), slave_id, start_addr, (unsigned)qty, (unsigned)(qty * 2));

  // Slave finden
  for (auto &srv : server_) {
    if (srv.server_id != slave_id) continue;
	if (!srv.enabled) {
		ESP_LOGW(TAG,
		"[Bus%u %s] WRITE rejected sid=%u start_addr=%u (slave disabled: reason=%s)",
		inst_id_, bus_name(), slave_id, start_addr, get_slave_disable_reason(slave_id));
	return false;
	}

    uint32_t token = ((uint32_t)inst_id_ << 28) | (seq_++ & 0x0FFFFFFF);

    // FC16: Write Multiple Registers (0x10)
    Error err = mb_->addRequest(token,
                                slave_id,
                                (uint8_t)ModbusFunctionCode::WRITE_MULT_REGISTERS,
                                start_addr,
								qty,
								cnt8,
								(uint16_t*) values.data());

    if (err != SUCCESS) {
      ModbusError me(err);
      ESP_LOGW(TAG,
        "[Bus%u %s] WRITE16 enqueue failed sid=%u addr=%u cnt=%u (%s)",
        inst_id_, bus_name(), slave_id, start_addr, values.size(), (const char *)me);
      return false;
    }

    // Write-Kontext merken
    write_state_   = WriteState::WRITE_SENT;
    write_sid_     = slave_id;
    write_addr_    = start_addr;
    write_count_   = values.size();
    write_fc_      = (uint8_t)ModbusFunctionCode::WRITE_MULT_REGISTERS;
    write_values_  = values;

    ESP_LOGI(TAG,
      "[Bus%u %s] WRITE16 queued sid=%u addr=%u cnt=%u",
      inst_id_, bus_name(), slave_id, start_addr, values.size());

	srv.write_count++;			// count slave write requests
	bus_request_count_++; 		// count bus write request as request
	bus_req_in_window_++;		// count bus write request as request
	if (bus_req_window_start_ == 0) bus_req_window_start_ = millis(); 	// count bus write request as request

    return true;
  } // end server list
  
  ESP_LOGW(TAG,
    "[Bus%u %s] WRITE rejected sid=%u addr=%u (slave not configured in server list)",
    inst_id_, bus_name(), slave_id, start_addr);
  return false;
}

void ModbusRegister::refresh_registers() {						// Refreshing ALL register blocks
  ESP_LOGI(TAG, "[Bus%u %s] Refreshing ALL register blocks", inst_id_, bus_name());

  for (auto &srv : server_) {
    for (auto &reg : srv.registers) {
      reg.done_once = false;
      reg.next_offset = 0;
      reg.last_complete = 0;
    }
  }
}
void ModbusRegister::refresh_registers(uint8_t slave_id) {		// Refreshing register blocks of slave
  for (auto &srv : server_) {
    if (srv.server_id != slave_id) continue;

    ESP_LOGI(TAG, "[Bus%u %s] Refreshing register blocks of slave %u",
             inst_id_, bus_name(), slave_id);

    for (auto &reg : srv.registers) {
      reg.done_once = false;
      reg.next_offset = 0;
      reg.last_complete = 0;
    }
    return;
  }
}

/* ===================== error ===================== */
void ModbusRegister::handle_error_(Error error, uint32_t token_low) {
  const uint32_t now = millis();

  // Wenn ein Write/Readback aktiv ist, wollen wir den Fehler diesem Slave zuordnen.
  const bool write_active = (write_state_ != WriteState::IDLE);
  const uint8_t target_sid = write_active ? write_sid_ : last_req_sid_;


  // errors also end a request -> count as RX for cycle timing
  this->cycle_on_rx_(target_sid, now);

  // account busy on error callbacks too (covers timeouts/CRC etc.)
  this->account_busy_(target_sid, now, true);

  // ---- Statistik / Disable-Handling pro Slave ----
  for (auto &srv : server_) {
    if (srv.server_id != target_sid) continue;

    srv.error_count++;
    //srv.consecutive_errors++;
	if (error == CRC_ERROR || error == SERVER_ID_MISMATCH) {
	// Bus/Frame noise → nicht gegen den Slave zählen (optional: eigenen bus_crc_counter++)
	// srv.error_count++ kannst du lassen, aber consecutive_errors NICHT erhöhen
	} else {
	srv.consecutive_errors++;
	}


    if (srv.consecutive_errors >= SLAVE_MAX_CONSEC_ERRORS) {
      srv.enabled = false;
      srv.disabled_since = now;

      if (srv.last_ok_rx == 0) {
        srv.disable_reason = SlaveDisableReason::NO_RESPONSE;  // nie erfolgreich geantwortet
        ESP_LOGE(TAG, "[Bus%u %s] DISABLED slave %u (NO_RESPONSE – likely not present)",
                 inst_id_, bus_name(), srv.server_id);
      } else {
        srv.disable_reason = SlaveDisableReason::ERROR_THRESHOLD;  // war mal erreichbar
        ESP_LOGE(TAG, "[Bus%u %s] DISABLED slave %u (ERROR_THRESHOLD)",
                 inst_id_, bus_name(), srv.server_id);
      }
    }
    break;
  }

  // ---- Fehler loggen ----
  ModbusError me(error);
  ESP_LOGW(TAG,
           "[Bus%u %s] ERROR token=%08lX sid=%u (%s)%s",
           inst_id_, bus_name(), token_low, target_sid, (const char *)me,
           write_active ? " [write_active]" : "");

  // ---- Wenn Write/Readback betroffen: Zustand IMMER sauber beenden ----
  if (write_active && target_sid == write_sid_) {
    ESP_LOGE(TAG,
      "[Bus%u %s] WRITE/READBACK failed sid=%u addr=%u fc=%u state=%u -> reset write state",
      inst_id_, bus_name(),
      write_sid_, write_addr_, write_fc_, (unsigned)write_state_);

    write_state_ = WriteState::IDLE;
    write_values_.clear();

    // Optional: Kontext neutralisieren, damit danach kein alter Kontext stört
    last_req_sid_ = 0;
    last_req_fc_ = 0;
    last_req_count_ = 0;
    last_req_block_start_ = 0xFFFF;
    last_req_offset_ = 0;
    last_req_start_ = 0;
  }
}

/* ============= bus and slave cycles ============== */
uint32_t ModbusRegister::get_slave_last_cycle_duration_ms(uint8_t sid) const {
  for (const auto &s : server_) if (s.server_id == sid) return s.last_cycle_duration_ms;
  return 0;
}
uint32_t ModbusRegister::get_slave_last_cycle_req_count(uint8_t sid) const {
  for (const auto &s : server_) if (s.server_id == sid) return s.last_cycle_req_count;
  return 0;
}
uint64_t ModbusRegister::get_slave_cycle_total_ms(uint8_t sid) const {
  for (const auto &s : server_) if (s.server_id == sid) return s.cycle_total_ms;
  return 0;
}
uint64_t ModbusRegister::get_slave_cycle_total_req_count(uint8_t sid) const {
  for (const auto &s : server_) if (s.server_id == sid) return s.cycle_total_req_count;
  return 0;
}
uint64_t ModbusRegister::get_slave_busy_total_ms(uint8_t sid) const {
  for (const auto &srv : server_) if (srv.server_id == sid) return srv.busy_total_ms;
  return 0;
}
uint64_t ModbusRegister::get_slave_busy_window_ms(uint8_t sid) const {
  for (const auto &srv : server_) if (srv.server_id == sid) return srv.busy_window_ms;
  return 0;
}
uint32_t ModbusRegister::get_bus_last_cycle_req_count() const { return bus_last_cycle_req_count_; }
uint64_t ModbusRegister::get_bus_cycle_total_ms() const { return bus_cycle_total_ms_; }
uint64_t ModbusRegister::get_bus_cycle_total_req_count() const { return bus_cycle_total_req_count_; }
uint32_t ModbusRegister::get_bus_cycle_seq() const { return bus_cycle_seq_; }
void ModbusRegister::cycle_on_request_(uint8_t sid, uint32_t now) {
  // init served vector size if needed
  if (bus_cycle_served_.size() != server_.size()) {
    bus_cycle_served_.assign(server_.size(), 0);
  }

  // start cycle on first request
  if (!bus_cycle_active_) {
    bus_cycle_active_ = true;
    bus_cycle_start_ms_ = now;
    bus_cycle_last_rx_ms_ = 0;
    bus_cycle_req_count_ = 0;
    bus_cycle_served_count_ = 0;

    // compute enabled slaves count (only those participate in cycle)
    bus_cycle_enabled_count_ = 0;
    for (const auto &s : server_) if (s.enabled) bus_cycle_enabled_count_++;

    std::fill(bus_cycle_served_.begin(), bus_cycle_served_.end(), 0);

    ESP_LOGVV(TAG, "[Bus%u %s] CYCLE start enabled_slaves=%u",
              inst_id_, bus_name(), (unsigned)bus_cycle_enabled_count_);
  }

  bus_cycle_req_count_++;

  // mark slave served (first request for that slave in this cycle)
  for (size_t i = 0; i < server_.size(); i++) {
    auto &s = server_[i];
    if (s.server_id != sid) continue;
    if (!s.enabled) break;  // disabled slaves don't participate

    if (!bus_cycle_served_[i]) {
      bus_cycle_served_[i] = 1;
      bus_cycle_served_count_++;
    }

    if (!s.cycle_active) {
      s.cycle_active = true;
      s.cycle_start_ms = now;
      s.cycle_last_rx_ms = 0;
      s.cycle_req_count = 0;
      ESP_LOGVV(TAG, "[Bus%u %s] CYCLE slave=%u start", inst_id_, bus_name(), sid);
    }
    s.cycle_req_count++;
    break;
  }
}
void ModbusRegister::cycle_on_rx_(uint8_t sid, uint32_t now) {
  if (!bus_cycle_active_) return;
  bus_cycle_last_rx_ms_ = now;

  for (auto &s : server_) {
    if (s.server_id != sid) continue;
    if (!s.cycle_active) return;
    s.cycle_last_rx_ms = now;
    return;
  }
}
void ModbusRegister::cycle_finalize_if_done_(uint32_t now) {
  if (!bus_cycle_active_) return;
  if (bus_cycle_enabled_count_ == 0) return;
  if (bus_cycle_served_count_ < bus_cycle_enabled_count_) return;

  // IMPORTANT: Do not finalize a cycle before we have at least one RX timestamp.
  if (bus_cycle_last_rx_ms_ == 0) {
    ESP_LOGVV(TAG, "[Bus%u %s] CYCLE finalize skipped (no RX yet)",
              inst_id_, bus_name());
    return;
  }

  // ============================================================
  // ✅ NEW: ensure every active slave has at least one RX
  // ============================================================
  for (const auto &s : server_) {
    if (!s.cycle_active) continue;

    if (s.cycle_last_rx_ms == 0) {
      ESP_LOGVV(TAG,
        "[Bus%u %s] CYCLE finalize delayed (slave %u has no RX yet)",
        inst_id_, bus_name(), s.server_id);
      return;
    }
  }

  // we are in loop() with pendingRequests()==0 and write_state==IDLE already
  const uint32_t end_ms = bus_cycle_last_rx_ms_;
  const uint32_t dur_ms =
      (end_ms >= bus_cycle_start_ms_) ? (end_ms - bus_cycle_start_ms_) : 0;

  // store into members used by getters
  bus_last_cycle_duration_ms_ = dur_ms;
  bus_last_cycle_req_count_   = bus_cycle_req_count_;
  bus_cycle_seq_++;

  bus_cycle_total_ms_        += bus_last_cycle_duration_ms_;
  bus_cycle_total_req_count_ += bus_last_cycle_req_count_;

  ESP_LOGVV(TAG,
    "[Bus%u %s] CYCLE end duration=%ums reqs=%u",
    inst_id_, bus_name(),
    (unsigned)bus_last_cycle_duration_ms_,
    (unsigned)bus_last_cycle_req_count_);

  // extra diagnostic
  ESP_LOGVV(TAG,
    "[Bus%u %s] CYCLE stored duration=%u seq=%u",
    inst_id_, bus_name(),
    (unsigned)bus_last_cycle_duration_ms_,
    (unsigned)bus_cycle_seq_);

  // finalize per-slave cycle metrics
  for (auto &s : server_) {
    if (!s.cycle_active) continue;

    // now guaranteed: s.cycle_last_rx_ms > 0
    uint32_t s_end = s.cycle_last_rx_ms;

    s.last_cycle_duration_ms =
        (s_end >= s.cycle_start_ms) ? (s_end - s.cycle_start_ms) : 0;

    s.last_cycle_req_count = s.cycle_req_count;
    s.cycle_total_ms       += s.last_cycle_duration_ms;
    s.cycle_total_req_count += s.last_cycle_req_count;

    ESP_LOGVV(TAG,
      "[Bus%u %s] CYCLE slave=%u end duration=%ums reqs=%u",
      inst_id_, bus_name(), s.server_id,
      (unsigned)s.last_cycle_duration_ms,
      (unsigned)s.last_cycle_req_count);

    // reset slave cycle state
    s.cycle_active     = false;
    s.cycle_start_ms   = 0;
    s.cycle_last_rx_ms = 0;
    s.cycle_req_count  = 0;
  }

  // reset bus cycle state
  bus_cycle_active_        = false;
  bus_cycle_start_ms_      = 0;
  bus_cycle_last_rx_ms_    = 0;
  bus_cycle_req_count_     = 0;
  bus_cycle_served_count_  = 0;
  bus_cycle_enabled_count_ = 0;
  std::fill(bus_cycle_served_.begin(), bus_cycle_served_.end(), 0);
}
uint32_t ModbusRegister::get_bus_last_cycle_duration_ms() const {
  // VV helps detect "why HA sees 0" (called only when your template sensor updates)
  ESP_LOGVV(TAG, "[Bus%u %s] getter bus_last_cycle_duration_ms=%u seq=%u",
            inst_id_, bus_name(),
            (unsigned)bus_last_cycle_duration_ms_,
            (unsigned)bus_cycle_seq_);
  return bus_last_cycle_duration_ms_;
} // end get_bus_last_cycle_duration_ms

/* ===================== logging ===================== */
void ModbusRegister::log_slave_register_table_(uint8_t slave_id) {
  const uint32_t now = millis();

  for (auto &srv : server_) {
    if (srv.server_id != slave_id) continue;


    // --- Bus Timing / Debug Header ---
    // userInterval ist bus_delay_us_ (µs), timeout in ms, idswitch delay in ms
    // PendingRequests zur schnellen Diagnose
    uint32_t pending = mb_ ? mb_->pendingRequests() : 0;

    // next_allowed_tx_ als "in X ms" anzeigen (0 wenn frei)
    uint32_t wait_ms = 0;
    if (next_allowed_tx_ > now) wait_ms = next_allowed_tx_ - now;


    ESP_LOGI(TAG, "================ Register Dump [%s] Slave %u ================",
             bus_name(), srv.server_id);

    // Neue Spalten: INTV (Interval) und ONCE (done_once)
    ESP_LOGI(TAG, "%-7s %-4s %-12s %-8s %-10s %-5s",
             "ADDR", "FC", "VALUE", "AGE", "INTV", "ONCE");
    ESP_LOGI(TAG, "---------------------------------------------------------------------");

    for (uint16_t i = 0; i < srv.reg_size; i++) {
      const uint16_t addr = srv.reg_base + i;

      // AGE
      char age_buf[16];
	  if (!srv.valid[i] || srv.ts[i] == 0 || srv.ts[i] > now) {
		snprintf(age_buf, sizeof(age_buf), "n/a");
	  } else {
		format_age(now - srv.ts[i], age_buf, sizeof(age_buf));
	  }
      // passenden Block suchen (spezifischster = kleinster count)
      const RegisterBlockDef *best = nullptr;
      for (const auto &blk : srv.registers) {
        // function match (wenn du willst: für input/holding getrennt)
        if (blk.function != srv.fc_map[i]) continue;

        // range match
        if (addr < blk.start) continue;
        if (addr >= (uint32_t)blk.start + (uint32_t)blk.count) continue;

        if (best == nullptr || blk.count < best->count) {
          best = &blk;
        }
      }

      // INTV + ONCE
      char intv_buf[24];
      const char *once_str = "-";
      if (best != nullptr) {
        format_interval_short(best->interval_ms, intv_buf, sizeof(intv_buf));
        // done_once ist nur sinnvoll bei interval_ms==0 (once/startup)
        if (best->interval_ms == 0) once_str = best->done_once ? "yes" : "no";
        else once_str = "-";
      } else {
        snprintf(intv_buf, sizeof(intv_buf), "?");
        once_str = "?";
      }

      ESP_LOGI(TAG, "%-7u %-4u %-12u %-8s %-10s %-5s",
               addr,
               srv.fc_map[i],
               srv.raw[i],
               age_buf,
               intv_buf,
               once_str);
    }

    ESP_LOGI(TAG, "=====================================================================");
    return;
  }
}
void ModbusRegister::log_stats_table_(uint32_t now) {
  ESP_LOGI(TAG,
    "================ Modbus Stats [%s] (Bus%u) ================",
    bus_name(), inst_id_);

  // ---- Bus RPM (Reads + Writes) ----
  float bus_rpm = 0.0f;
  if (bus_req_window_start_ > 0) {
    uint32_t dt = now - bus_req_window_start_;
    if (dt > 0) {
      bus_rpm = (bus_req_in_window_ * 60000.0f) / dt;
    }
  }

  ESP_LOGI(TAG,
    "Bus: slaves=%u  total_requests=%u  rpm=%.1f",
    (unsigned)server_.size(),
    (unsigned)bus_request_count_,
    bus_rpm);

  ESP_LOGI(TAG,
    "BusBusy: total=%llums  window(5m)=%llums",
    (unsigned long long)bus_busy_total_ms_,
    (unsigned long long)bus_busy_window_ms_);

  // -------------------------------------------------------------------
  // ✅ NEW: Bus timing parameters (what you configured / what is active)
  // -------------------------------------------------------------------
  uint32_t pending = mb_ ? mb_->pendingRequests() : 0;

  // optional runtime gating (if you use it)
  uint32_t next_tx_in_ms = 0;
  if (next_allowed_tx_ > now) next_tx_in_ms = next_allowed_tx_ - now;

  ESP_LOGI(TAG,
    "BusTiming: baud=%lu  bus_delay=%luus  idswitch_delay=%lums  timeout=%lums  pending=%lu  last_tx_sid=%u  next_tx_in=%lums",
    (unsigned long) expected_baudrate_,
    (unsigned long) bus_delay_us_,
    (unsigned long) bus_idswitch_delay_ms_,
    (unsigned long) bus_timeout_ms_,
    (unsigned long) pending,
    (unsigned) last_tx_sid_,
    (unsigned long) next_tx_in_ms);

  ESP_LOGI(TAG,
    "--------------------------------------------------------------------------");
  ESP_LOGI(TAG,
    "%-6s %-6s %-10s %-8s %-8s %-8s %-10s %-6s",
    "SID", "STATE", "REQ", "READ", "WRITE", "RPM", "LAST_OK", "ERR");
  ESP_LOGI(TAG,
    "--------------------------------------------------------------------------");

  // ---- Per Slave ----
  for (auto &srv : server_) {

    // ---- Slave RPM (Reads + Writes) ----
    float srv_rpm = 0.0f;
    if (srv.req_window_start > 0) {
      uint32_t dt = now - srv.req_window_start;
      if (dt > 0) {
        srv_rpm = (srv.req_in_window * 60000.0f) / dt;
      }
    }

    const char *state = srv.enabled ? "EN" : "DIS";
    const char *reason =
      (srv.disable_reason == SlaveDisableReason::NONE) ? "-" :
      (srv.disable_reason == SlaveDisableReason::MANUAL) ? "MANUAL" :
      (srv.disable_reason == SlaveDisableReason::ERROR_THRESHOLD) ? "ERROR" :
      (srv.disable_reason == SlaveDisableReason::TIMEOUT) ? "TIMEOUT" :
      (srv.disable_reason == SlaveDisableReason::NO_RESPONSE) ? "NO_RESP" : "?";

    // ---- LAST_OK sauber als String ----
    char last_ok_buf[16];
    if (srv.last_ok_rx == 0 || srv.last_ok_rx > now) {
      snprintf(last_ok_buf, sizeof(last_ok_buf), "n/a");
    } else {
      uint32_t age_s = (now - srv.last_ok_rx) / 1000;
      snprintf(last_ok_buf, sizeof(last_ok_buf), "%lus", (unsigned long)age_s);
    }

    ESP_LOGI(TAG,
      "%-6u %-6s %-10lu %-8lu %-8lu %-8.1f %-10s %-6lu",
      srv.server_id,
      state,
      srv.request_count,
      srv.read_count,
      srv.write_count,
      srv_rpm,
      last_ok_buf,
      srv.error_count);

    // VERY_VERBOSE slave busy (keeps INFO table clean; enable via logger)
    ESP_LOGVV(TAG,
      "[Bus%u %s] slave=%u busy_total=%llums busy_window=%llums",
      inst_id_, bus_name(), srv.server_id,
      (unsigned long long)srv.busy_total_ms,
      (unsigned long long)srv.busy_window_ms);

    // ---- Disable reason separat ausgeben ----
    if (!srv.enabled) {
      ESP_LOGI(TAG,
        "       ↳ disabled_reason=%s since=%lus",
        reason,
        srv.disabled_since ? (now - srv.disabled_since) / 1000 : 0);
    }
  }

  ESP_LOGI(TAG,
    "================ End Modbus Stats [%s] ========================",
    bus_name());
}
void ModbusRegister::log_all_registers_() {
  for (auto &srv : server_) log_slave_register_table_(srv.server_id);
}
void ModbusRegister::log_all_registers_(uint8_t slave_id) {
  log_slave_register_table_(slave_id);
}

/* ===================== dump ===================== */
void ModbusRegister::dump_config() {
  ESP_LOGCONFIG(TAG, "[Bus%u %s] version=%s slaves=%u bus_requests=%u",
                inst_id_, bus_name(), MODBUS_REGISTER_VERSION, (unsigned)server_.size(), (unsigned)bus_request_count_);
}
void ModbusRegister::dump_registers_now() {
  log_stats_table_(millis());
}
void ModbusRegister::dump_registers_now(uint8_t slave_id) {
  log_slave_register_table_(slave_id);
}

/* ============== Register MAP Getter API ================ */
bool          ModbusRegister::get_u16(uint8_t slave_id, uint16_t addr, uint16_t &out) {
  for (auto &srv : server_) {
    if (srv.server_id != slave_id) continue;
    if (addr < srv.reg_base) return false;
    uint16_t idx = addr - srv.reg_base;
    if (idx >= srv.reg_size) return false;
    if (!srv.valid[idx]) return false;

    out = srv.raw[idx];
    return true;
  }
  return false;
}
uint16_t      ModbusRegister::get_u16(uint8_t slave_id, uint16_t addr) {
  uint16_t v;
  if (get_u16(slave_id, addr, v)) return v;
  return 0;
}

bool          ModbusRegister::get_i16(uint8_t sid, uint16_t addr, int16_t &out) {
  uint16_t v;
  if (!get_u16(sid, addr, v)) return false;
  out = (int16_t)v;
  return true;
}
int16_t       ModbusRegister::get_i16(uint8_t sid, uint16_t addr) {
  int16_t v;
  return get_i16(sid, addr, v) ? v : 0;
}

bool          ModbusRegister::get_u32(uint8_t sid, uint16_t addr, uint32_t &out) {
  uint16_t hi, lo;
  if (!get_u16(sid, addr, hi)) return false;
  if (!get_u16(sid, addr + 1, lo)) return false;
  out = ((uint32_t)hi << 16) | lo;
  return true;
}
uint32_t      ModbusRegister::get_u32(uint8_t sid, uint16_t addr) {
  uint32_t v;
  return get_u32(sid, addr, v) ? v : 0;
}

bool          ModbusRegister::get_i32(uint8_t sid, uint16_t addr, int32_t &out) {
  uint32_t v;
  if (!get_u32(sid, addr, v)) return false;
  out = (int32_t)v;
  return true;
}
int32_t       ModbusRegister::get_i32(uint8_t sid, uint16_t addr) {
  int32_t v;
  return get_i32(sid, addr, v) ? v : 0;
}

bool          ModbusRegister::get_u64(uint8_t sid, uint16_t addr, uint64_t &out) {
  uint64_t v = 0;
  for (int i = 0; i < 4; i++) {
    uint16_t w;
    if (!get_u16(sid, addr + i, w)) return false;
    v = (v << 16) | w;
  }
  out = v;
  return true;
}
uint64_t      ModbusRegister::get_u64(uint8_t sid, uint16_t addr) {
  uint64_t v;
  return get_u64(sid, addr, v) ? v : 0;
}

bool          ModbusRegister::get_i64(uint8_t sid, uint16_t addr, int64_t &out) {
  uint64_t v;
  if (!get_u64(sid, addr, v)) return false;
  out = (int64_t)v;
  return true;
}
int64_t       ModbusRegister::get_i64(uint8_t sid, uint16_t addr) {
  int64_t v;
  return get_i64(sid, addr, v) ? v : 0;
}

bool          ModbusRegister::get_bit(uint8_t sid, uint16_t addr, uint8_t bit) {
  if (bit > 15) return false;
  uint16_t v;
  if (!get_u16(sid, addr, v)) return false;
  return (v >> bit) & 0x01;
}

bool          ModbusRegister::get_float(uint8_t sid, uint16_t addr, float &out) {
  uint32_t raw;
  if (!get_u32(sid, addr, raw)) return false;

  static_assert(sizeof(float) == 4, "float must be 32-bit");
  std::memcpy(&out, &raw, sizeof(float));
  return true;
}
float         ModbusRegister::get_float(uint8_t sid, uint16_t addr) {
  float v = 0.0f;
  get_float(sid, addr, v);
  return v;
}

bool          ModbusRegister::get_double(uint8_t sid, uint16_t addr, double &out) {
  uint64_t raw;
  if (!get_u64(sid, addr, raw)) return false;

  static_assert(sizeof(double) == 8, "double must be 64-bit");
  std::memcpy(&out, &raw, sizeof(double));
  return true;
}
double        ModbusRegister::get_double(uint8_t sid, uint16_t addr) {
  double v = 0.0;
  get_double(sid, addr, v);
  return v;
}

bool          ModbusRegister::get_custom_kelvin100_to_c(uint8_t sid,
                                               uint16_t addr,
                                               float &out) {
  uint16_t raw;
  if (!get_u16(sid, addr, raw)) {
    return false;  // Register nicht gültig / noch nicht gelesen
  }

  // Plausibilitätsbereich: -30°C .. +85°C
  if (raw <= 24315 || raw >= 35815) {
    return false;
  }

  out = (float)raw / 100.0f - 273.15f;
  return true;
}
float         ModbusRegister::get_custom_kelvin100_to_c(uint8_t sid, uint16_t addr) {
  float v;
  if (get_custom_kelvin100_to_c(sid, addr, v)) {
    return v;
  }
  return NAN;
}

bool          ModbusRegister::get_custom_runtime_dhms(uint8_t sid, uint16_t addr, std::string &out) {
  uint32_t sec;
  if (!get_u32(sid, addr, sec)) {   // nutzt deine zentrale Map + valid[] Checks
    return false;
  }

  // Optional: Plausibilität (z.B. < 10 Jahre)
  // if (sec > 10UL * 365UL * 86400UL) return false;

  out = format_runtime_dhms_(sec, false);  // false = ohne Sekunden
  return true;
}
std::string   ModbusRegister::get_custom_runtime_dhms(uint8_t sid, uint16_t addr) {
  std::string s;
  if (get_custom_runtime_dhms(sid, addr, s)) return s;
  return std::string("n/a");
}

bool          ModbusRegister::get_custom_version(uint8_t sid, uint16_t addr, std::string &out) {
  uint16_t raw;
  if (!get_u16(sid, addr, raw)) return false;

  // optional: 0 = unbekannt
  if (raw == 0) return false;

  out = format_version_(raw);
  return true;
}
std::string   ModbusRegister::get_custom_version(uint8_t sid, uint16_t addr) {
  std::string s;
  if (get_custom_version(sid, addr, s)) return s;
  return "n/a";
}

bool          ModbusRegister::as_bool(uint32_t value, uint32_t false_value) const {
  // true, wenn NICHT gleich false_value
  return value != false_value;
}
bool          ModbusRegister::as_bool(uint32_t value, uint32_t true_value, uint32_t false_value) const {
  if (value == true_value)  return true;
  if (value == false_value) return false;
  // konservativ: unbekannt -> false
  return false;
}
bool          ModbusRegister::get_bool_u16(uint8_t sid, uint16_t addr, uint16_t false_value) {
  uint16_t v;
  if (!get_u16(sid, addr, v)) return false;      // wenn nicht gültig gelesen -> false
  return v != false_value;
}
bool          ModbusRegister::get_bool_u16(uint8_t sid, uint16_t addr, uint16_t true_value, uint16_t false_value) {
  uint16_t v;
  if (!get_u16(sid, addr, v)) return false;
  if (v == true_value)  return true;
  if (v == false_value) return false;
  return false;
}
bool          ModbusRegister::get_bool_u32(uint8_t sid, uint16_t addr, uint32_t false_value) {
  uint32_t v;
  if (!get_u32(sid, addr, v)) return false;
  return v != false_value;
}
bool          ModbusRegister::get_bool_u32(uint8_t sid, uint16_t addr, uint32_t true_value, uint32_t false_value) {
  uint32_t v;
  if (!get_u32(sid, addr, v)) return false;
  if (v == true_value)  return true;
  if (v == false_value) return false;
  return false;
}


/* ============== Register MAP Setter API ================ */
bool          ModbusRegister::write_u16(uint8_t sid, uint16_t addr, uint16_t v) {
  return write_register(sid, addr, v);
}
bool          ModbusRegister::write_i16(uint8_t sid, uint16_t addr, int16_t v) {
  return write_register(sid, addr, (uint16_t)v);
}

bool          ModbusRegister::write_u32(uint8_t sid, uint16_t addr, uint32_t v) {
  return write_register(sid, addr, {
    (uint16_t)(v >> 16),
    (uint16_t)(v & 0xFFFF)
  });
}
bool          ModbusRegister::write_i32(uint8_t sid, uint16_t addr, int32_t v) {
  return write_u32(sid, addr, (uint32_t)v);
}

bool          ModbusRegister::write_u64(uint8_t sid, uint16_t addr, uint64_t v) {
  std::vector<uint16_t> regs;
  for (int i = 3; i >= 0; i--)
    regs.push_back((v >> (i * 16)) & 0xFFFF);
  return write_register(sid, addr, regs);
}
bool          ModbusRegister::write_i64(uint8_t sid, uint16_t addr, int64_t v) {
  return write_u64(sid, addr, (uint64_t)v);
}

bool          ModbusRegister::write_bit(uint8_t sid, uint16_t addr, uint8_t bit, bool val) {
  if (bit > 15) return false;
  uint16_t cur;
  if (!get_u16(sid, addr, cur)) return false;

  if (val) cur |= (1 << bit);
  else     cur &= ~(1 << bit);

  return write_register(sid, addr, cur);
}

bool          ModbusRegister::write_float(uint8_t sid, uint16_t addr, float value) {
  static_assert(sizeof(float) == 4, "float must be 32-bit");

  uint32_t raw;
  std::memcpy(&raw, &value, sizeof(float));

  return write_u32(sid, addr, raw);
}
bool          ModbusRegister::write_double(uint8_t sid, uint16_t addr, double value) {
  static_assert(sizeof(double) == 8, "double must be 64-bit");

  uint64_t raw;
  std::memcpy(&raw, &value, sizeof(double));

  return write_u64(sid, addr, raw);
}

/* ============== Statistic API ================ */
uint32_t      ModbusRegister::get_bus_request_count() const {
  return bus_request_count_;
}
float         ModbusRegister::get_bus_requests_per_min() const {
  if (bus_req_window_start_ == 0) return 0.0f;
  uint32_t dt = millis() - bus_req_window_start_;
  if (dt == 0) return 0.0f;
  return (bus_req_in_window_ * 60000.0f) / dt;
}
std::string   ModbusRegister::get_bus_rpm_str(uint8_t decimals, bool with_unit) const {
  float rpm = get_bus_requests_per_min();
  return format_rpm_str_(rpm, decimals, with_unit);
}

uint16_t      ModbusRegister::get_slave_count() const {
  return server_.size();
}

bool          ModbusRegister::is_slave_enabled(uint8_t sid) const {
  for (auto &srv : server_) {
    if (srv.server_id == sid) return srv.enabled;
  }
  return false;
}
void          ModbusRegister::set_slave_enabled(uint8_t sid, bool en) {
  const uint32_t now = millis();

  for (auto &srv : server_) {
    if (srv.server_id != sid) continue;

    srv.enabled = en;

    // immer Reset der "Disable Session"
    srv.disabled_since = 0;
    srv.consecutive_errors = 0;

    if (en) {
      srv.disable_reason = SlaveDisableReason::NONE;

      // ✅ WICHTIG: verhindert sofortiges Re-Disable durch TIMEOUT-Check
      srv.last_ok_rx = 0;

      // optional: Stats Fenster neu starten, damit RPM sauber neu beginnt
      srv.req_window_start = 0;
      srv.req_in_window = 0;

      ESP_LOGI(TAG, "[%s] Slave %u ENABLED (manual)", bus_name(), sid);

      // optional: Register-Plan neu starten (damit er sofort wieder pollt)
      refresh_registers(sid);

    } else {
      srv.disable_reason = SlaveDisableReason::MANUAL;
      ESP_LOGW(TAG, "[%s] Slave %u DISABLED (manual)", bus_name(), sid);
    }
    return;
  }
}

uint32_t      ModbusRegister::get_slave_error_count(uint8_t sid) const {
  for (auto &srv : server_) {
    if (srv.server_id == sid) return srv.error_count;
  }
  return 0;
}
uint32_t      ModbusRegister::get_slave_request_count(uint8_t sid) const {
  for (auto &srv : server_) {
    if (srv.server_id == sid) return srv.request_count;
  }
  return 0;
}
float         ModbusRegister::get_slave_requests_per_min(uint8_t sid) const {
  for (auto &srv : server_) {
    if (srv.server_id != sid) continue;
    if (srv.req_window_start == 0) return 0.0f;
    uint32_t dt = millis() - srv.req_window_start;
    if (dt == 0) return 0.0f;
    return (srv.req_in_window * 60000.0f) / dt;
  }
  return 0.0f;
}
uint32_t      ModbusRegister::get_slave_consecutive_errors(uint8_t sid) const {
  for (auto &srv : server_) {
    if (srv.server_id == sid) return srv.consecutive_errors;
  }
  return 0;
}
uint32_t      ModbusRegister::get_slave_last_ok_age(uint8_t sid) const {
  for (auto &srv : server_) {
    if (srv.server_id == sid) {
      if (srv.last_ok_rx == 0) return 0;
      return (millis() - srv.last_ok_rx) / 1000;
    }
  }
  return 0;
}
uint32_t      ModbusRegister::get_slave_write_count(uint8_t sid) const {
  for (auto &srv : server_) {
    if (srv.server_id == sid) return srv.write_count;
  }
  return 0;
}
std::string   ModbusRegister::get_slave_rpm_str(uint8_t sid, uint8_t decimals, bool with_unit) const {
  float rpm = get_slave_requests_per_min(sid);
  return format_rpm_str_(rpm, decimals, with_unit);
}
std::string   ModbusRegister::get_slave_write_count_str(uint8_t sid) const {
  return std::to_string(get_slave_write_count(sid));
}

}  // namespace modbus_register
}  // namespace esphome