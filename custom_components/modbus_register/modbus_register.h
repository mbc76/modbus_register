#pragma once
#define MODBUS_REGISTER_VERSION "0.9.1"
#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include <vector>
#include <string>
#include <memory>
#include <limits>
#include <deque>

#include "ModbusClientRTU.h"
#include "uart_device_stream.h"


namespace esphome {
namespace modbus_register {

// interval_ms semantics:
//   0              -> once (startup only)
//   UINT32_MAX     -> realtime (bus-paced)
//   else           -> periodic (ms)
constexpr uint32_t INTERVAL_REALTIME = std::numeric_limits<uint32_t>::max();

enum class WriteState : uint8_t {
  IDLE = 0,
  WRITE_SENT,
  READBACK_SENT
};

enum class SlaveDisableReason : uint8_t {
  NONE = 0,
  MANUAL,           // später via Home Assistant
  ERROR_THRESHOLD,  // zu viele Fehler in Folge
  TIMEOUT,          // zu lange keine gültige Antwort
  NO_RESPONSE        // permanent (Slave existiert nicht)
};

enum class ModbusFunctionCode : uint8_t {
  ANY_FUNCTION_CODE       = 0x00, // Only valid for server to register function codes
  READ_COIL               = 0x01,
  READ_DISCR_INPUT        = 0x02,
  READ_HOLD_REGISTER      = 0x03,
  READ_INPUT_REGISTER     = 0x04,
  WRITE_COIL              = 0x05,
  WRITE_HOLD_REGISTER     = 0x06,
  READ_EXCEPTION_SERIAL   = 0x07,
  DIAGNOSTICS_SERIAL      = 0x08,
  READ_COMM_CNT_SERIAL    = 0x0B,
  READ_COMM_LOG_SERIAL    = 0x0C,
  WRITE_MULT_COILS        = 0x0F,
  WRITE_MULT_REGISTERS    = 0x10,
  REPORT_SERVER_ID_SERIAL = 0x11,
  READ_FILE_RECORD        = 0x14,
  WRITE_FILE_RECORD       = 0x15,
  MASK_WRITE_REGISTER     = 0x16,
  R_W_MULT_REGISTERS      = 0x17,
  READ_FIFO_QUEUE         = 0x18,
  ENCAPSULATED_INTERFACE  = 0x2B,
  USER_DEFINED_41         = 0x41,
  USER_DEFINED_42         = 0x42,
  USER_DEFINED_43         = 0x43,
  USER_DEFINED_44         = 0x44,
  USER_DEFINED_45         = 0x45,
  USER_DEFINED_46         = 0x46,
  USER_DEFINED_47         = 0x47,
  USER_DEFINED_48         = 0x48,
  USER_DEFINED_64         = 0x64,
  USER_DEFINED_65         = 0x65,
  USER_DEFINED_66         = 0x66,
  USER_DEFINED_67         = 0x67,
  USER_DEFINED_68         = 0x68,
  USER_DEFINED_69         = 0x69,
  USER_DEFINED_6A         = 0x6A,
  USER_DEFINED_6B         = 0x6B,
  USER_DEFINED_6C         = 0x6C,
  USER_DEFINED_6D         = 0x6D,
  USER_DEFINED_6E         = 0x6E,
};

struct RegisterBlockDef {
  uint16_t start;
  uint16_t count;
  uint8_t function;        // FC03/FC04
  uint32_t interval_ms;

  // Scheduling state
  bool done_once{false};           // only used when interval_ms==0
  uint16_t next_offset{0};         // chunk progress
  uint32_t last_complete{0};       // timestamp when full block finished (periodic gating)

  // stats per block
  uint32_t request_count{0};
  uint32_t update_count{0};
  uint32_t error_count{0};
};

struct ServerDef {
  uint8_t server_id;
  std::vector<RegisterBlockDef> registers;	// Poll plan blocks

  // ---- Central Register Map ----
  uint16_t reg_base{0};                     // smallest address in map
  uint16_t reg_size{0};                     // number of registers in map
  std::vector<uint16_t> raw;                // raw values
  std::vector<uint32_t> ts;                 // last update timestamp per register (millis)
  std::vector<uint8_t> valid;               // 0/1
  std::vector<uint8_t> fc_map;              // metadata per address

  // ---- Slave health / state ----
  bool enabled{true};                         // <--- NEU
  SlaveDisableReason disable_reason{SlaveDisableReason::NONE};
  uint32_t disabled_since{0};

  uint32_t last_ok_rx{0};                     // 0 = never letzte erfolgreiche Antwort
  uint32_t consecutive_errors{0};             // Fehler in Folge

  // ---- Stats ----
  uint32_t request_count{0};
  uint32_t read_count{0};
  uint32_t write_count{0};
  uint32_t error_count{0};
  uint32_t req_window_start{0};
  uint32_t req_in_window{0};

  // ---- Cycle metrics (includes realtime + interval-based reads) ----
  bool     cycle_active{false};
  uint32_t cycle_start_ms{0};
  uint32_t cycle_last_rx_ms{0};
  uint32_t cycle_req_count{0};

  uint32_t last_cycle_duration_ms{0};
  uint32_t last_cycle_req_count{0};
  uint64_t cycle_total_ms{0};
  uint64_t cycle_total_req_count{0};

  // ---- Timing / Busy metrics ----
  uint32_t last_tx_ms{0};            			// when a request to this slave was enqueued
  uint64_t busy_total_ms{0};         			// accumulated response wait time
  uint64_t busy_window_ms{0};        			// busy time in current window
  size_t rr_realtime_reg_idx{0};  				// round-robin index over realtime register blocks

  // ---- Realtime cycle state (per slave) ----
  bool realtime_active{false};
  uint32_t realtime_start_ms{0};
  uint32_t realtime_last_rx_ms{0};
  uint32_t realtime_block_count{0};      // number of realtime blocks
  uint32_t realtime_block_done{0};       // blocks already served
  std::vector<uint8_t> realtime_done;    // per register block
};

struct PendingWrite {
  uint8_t sid;
  uint16_t addr;
  std::vector<uint16_t> values;  // size==1 => FC06, >1 => FC16
};

class ModbusRegister : public Component, public uart::UARTDevice {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;

  void set_rts_pin(int8_t pin) { rts_pin_ = pin; }
  void set_max_register_request(uint16_t n) { max_regs_per_request_ = n; }

  void set_bus_name(const std::string &name) { bus_name_ = name; }
  const char *bus_name() const { return bus_name_.c_str(); }

  void add_register_block(uint8_t server_id,
                          uint8_t function,
                          uint16_t start,
                          uint16_t count,
                          uint32_t interval_ms);

  void handle_data_(ModbusMessage msg, uint32_t token_low);
  void handle_error_(Error error, uint32_t token_low);
  
  bool write_register(uint8_t slave_id, uint16_t addr, uint16_t value); // write single holding register (FC06)
  bool write_register(uint8_t slave_id, uint16_t start_addr, const std::vector<uint16_t> &values); // write multiple holding registers (FC16)

  void dump_registers_now();											// dump slave table in esp log
  void dump_registers_now(uint8_t slave_id);							// dump single slave register in esp log

  void refresh_registers();                 							// alle Slaves register neu einlesen
  void refresh_registers(uint8_t slave_id); 							// nur ein Slave  alle register neu einlesen
  
  // getter API
  bool get_u16(uint8_t slave_id, uint16_t addr, uint16_t &out);  		// get register value as bool 
  uint16_t get_u16(uint8_t slave_id, uint16_t addr);					// get register value as uint16 yaml lambda: id(busname).get_u16(slaveaddress, registernumber);
  bool get_i16(uint8_t sid, uint16_t addr, int16_t &out);				// get register value as bool
  int16_t get_i16(uint8_t sid, uint16_t addr);							// get register value as int16
  bool get_u32(uint8_t sid, uint16_t addr, uint32_t &out);				// get register value as bool
  uint32_t get_u32(uint8_t sid, uint16_t addr);							// get register value as uint32
  bool get_i32(uint8_t sid, uint16_t addr, int32_t &out);				// get register value as bool
  int32_t get_i32(uint8_t sid, uint16_t addr);							// get register value as int32
  bool get_u64(uint8_t sid, uint16_t addr, uint64_t &out);				// get register value as bool
  uint64_t get_u64(uint8_t sid, uint16_t addr);							// get register value as uint64
  bool get_i64(uint8_t sid, uint16_t addr, int64_t &out);				// get register value as bool
  int64_t get_i64(uint8_t sid, uint16_t addr);							// get register value as int64
  bool get_bit(uint8_t sid, uint16_t addr, uint8_t bit);				// get register bit value as bool
  bool get_float(uint8_t sid, uint16_t addr, float &out);				// get register value as bool
  float get_float(uint8_t sid, uint16_t addr);							// get register value as float
  bool get_double(uint8_t sid, uint16_t addr, double &out);				// get register value as bool
  double get_double(uint8_t sid, uint16_t addr);						// get register value as double float

  uint32_t get_bus_request_count() const;								// get bus statistic
  uint16_t get_slave_count() const;										// get bus statistic
  float get_bus_requests_per_min() const;								// get bus statistic rpm (requests per minute)
  std::string get_bus_rpm_str(uint8_t decimals = 0, bool with_unit = true) const;	// convenience formatted strings for HA text_sensors

  // ---- Cycle metrics getters (for HA template sensors/text sensors) ----
  uint32_t get_bus_last_cycle_duration_ms() const;
  uint32_t get_bus_last_cycle_req_count() const;
  uint64_t get_bus_cycle_total_ms() const;
  uint64_t get_bus_cycle_total_req_count() const;
  uint32_t get_bus_cycle_seq() const;

  uint32_t get_slave_last_cycle_duration_ms(uint8_t sid) const;
  uint32_t get_slave_last_cycle_req_count(uint8_t sid) const;
  uint64_t get_slave_cycle_total_ms(uint8_t sid) const;
  uint64_t get_slave_cycle_total_req_count(uint8_t sid) const;

  uint64_t get_bus_busy_total_ms() const { return bus_busy_total_ms_; }  // ---- Busy time (ms) API (for HA template sensors) ----
  uint64_t get_bus_busy_window_ms() const { return bus_busy_window_ms_; } // ---- Busy time (ms) API (for HA template sensors) ----
  uint64_t get_slave_busy_total_ms(uint8_t sid) const;  				// ---- Busy time (ms) API (for HA template sensors) ----
  uint64_t get_slave_busy_window_ms(uint8_t sid) const;  				// ---- Busy time (ms) API (for HA template sensors) ----

  bool is_slave_enabled(uint8_t sid) const;								// get server state
  uint32_t get_slave_error_count(uint8_t sid) const;					// get server statistic
  uint32_t get_slave_request_count(uint8_t sid) const;					// get server statistic
  uint32_t get_slave_consecutive_errors(uint8_t sid) const;				// get server statistic
  uint32_t get_slave_last_ok_age(uint8_t sid) const;  					// get server statistic seconds
  const char *get_slave_disable_reason(uint8_t sid) const;				// get server statistic
  float get_slave_requests_per_min(uint8_t sid) const;					// get server statistic rpm (requests per minute)
  std::string get_slave_rpm_str(uint8_t sid, uint8_t decimals = 0, bool with_unit = true) const;	// convenience formatted strings for HA text_sensors
  uint32_t get_slave_write_count(uint8_t sid) const; 					// get server statistic write counter per slave
  std::string get_slave_write_count_str(uint8_t sid) const;				// convenience formatted strings for HA text_sensors

  bool  get_custom_kelvin100_to_c(uint8_t sid, uint16_t addr, float &out);	// custom get temp in C from Klevin/100
  float get_custom_kelvin100_to_c(uint8_t sid, uint16_t addr);				// custom get temp in C from Klevin/100
  
  bool get_custom_runtime_dhms(uint8_t sid, uint16_t addr, std::string &out);   // custom: runtime (seconds) -> "DDDd HHh MMm" (optional with seconds)
  std::string get_custom_runtime_dhms(uint8_t sid, uint16_t addr);				// custom: runtime (seconds) -> "DDDd HHh MMm" (optional with seconds)

  bool get_custom_version(uint8_t sid, uint16_t addr, std::string &out);// custom: version packed as integer (e.g. 12034 -> 12.0.34)
  std::string get_custom_version(uint8_t sid, uint16_t addr);			// custom: version packed as integer (e.g. 12034 -> 12.0.34)

  std::string fmt(float value, const char *unit = nullptr, int8_t decimals = 0) const;		// convertiert zahl aus funktion mit optionaler einheit und nachkommastelle
  std::string fmt(uint16_t value, const char *unit = nullptr, int8_t decimals = 0) const;	// convertiert zahl aus funktion mit optionaler einheit und nachkommastelle
  std::string fmt(int16_t value, const char *unit = nullptr, int8_t decimals = 0) const;	// convertiert zahl aus funktion mit optionaler einheit und nachkommastelle
  std::string fmt(uint32_t value, const char *unit = nullptr, int8_t decimals = 0) const;	// convertiert zahl aus funktion mit optionaler einheit und nachkommastelle
  std::string fmt(int32_t value, const char *unit = nullptr, int8_t decimals = 0) const;	// convertiert zahl aus funktion mit optionaler einheit und nachkommastelle

  // ---- Bool Getter Helpers ----
  bool as_bool(uint32_t value, uint32_t false_value = 0) const;								// true, wenn value != false_value (default false_value=0)
  bool as_bool(uint32_t value, uint32_t true_value, uint32_t false_value) const;			// explizit: true_value / false_value
  bool get_bool_u16(uint8_t sid, uint16_t addr, uint16_t false_value = 0);					// Convenience: direkt aus Register (u16)
  bool get_bool_u16(uint8_t sid, uint16_t addr, uint16_t true_value, uint16_t false_value); // Convenience: direkt aus Register (u16)
  bool get_bool_u32(uint8_t sid, uint16_t addr, uint32_t false_value = 0);					// Convenience: direkt aus Register (u32, 2 Register)
  bool get_bool_u32(uint8_t sid, uint16_t addr, uint32_t true_value, uint32_t false_value);	// Convenience: direkt aus Register (u32, 2 Register)

  // setter API
  bool write_u16(uint8_t sid, uint16_t addr, uint16_t value);								// set uint16 value yaml lambda: id(busname).write_u16(slaveaddress, registernumber, value);
  bool write_i16(uint8_t sid, uint16_t addr, int16_t value);								// set int16 value
  bool write_u32(uint8_t sid, uint16_t addr, uint32_t value);								// set uint32 value
  bool write_i32(uint8_t sid, uint16_t addr, int32_t value);								// set int32 value
  bool write_u64(uint8_t sid, uint16_t addr, uint64_t value);								// set uint64 value
  bool write_i64(uint8_t sid, uint16_t addr, int64_t value);								// set int64 value
  bool write_bit(uint8_t sid, uint16_t addr, uint8_t bit, bool value);  					// set Bit value
  bool write_float(uint8_t sid, uint16_t addr, float value);								// set float value
  bool write_double(uint8_t sid, uint16_t addr, double value);								// set double float value

  void set_slave_enabled(uint8_t sid, bool en);												// set server state
  void set_bus_delay(uint32_t us) { bus_delay_us_ = us; }									// set delays from yaml
  void set_bus_timeout(uint32_t ms) { bus_timeout_ms_ = ms; }								// set delays from yaml
  void set_bus_idswitch_delay(uint32_t ms) { bus_idswitch_delay_ms_ = ms; }  				// set delays from yaml

 private:
  std::vector<ServerDef> server_;
  std::string bus_name_;
  std::deque<PendingWrite> write_queue_;													// Local write queue (per ModbusRegister instance / per bus)

  uint32_t bus_request_count_{0};
  uint32_t bus_delay_us_{0};           // inter-frame delay (userInterval)
  uint32_t bus_timeout_ms_{200};       // eModbus timeout
  uint32_t bus_idswitch_delay_ms_{0};  // extra delay on SID change
  uint32_t next_allowed_tx_{0};
  uint8_t  last_tx_sid_{0};

  uint16_t max_regs_per_request_{29};
  int8_t rts_pin_{-1};
  uint32_t expected_baudrate_{115200};

  UARTDeviceStream stream_{this};
  std::unique_ptr<ModbusClientRTU> mb_;

  uint32_t seq_{1};
  uint8_t inst_id_{0};

  // last request context (1 outstanding only)
  uint8_t  last_req_sid_{0};
  uint8_t  last_req_fc_{0};
  uint16_t last_req_block_start_{0};
  uint16_t last_req_offset_{0};
  uint16_t last_req_count_{0};
  uint16_t last_req_start_{0};      // <-- new: absolute start address of this chunk
  size_t rr_realtime_idx_{0};		// liste der slaves pro bus

  bool send_request_(ServerDef &srv, RegisterBlockDef &reg, uint32_t now);
  void account_busy_(uint8_t sid, uint32_t now, bool is_error);

  static constexpr size_t WRITE_QUEUE_MAX = 20;
  static constexpr uint8_t MAX_INSTANCES = 4;
  static ModbusRegister *instances_[MAX_INSTANCES];
  static uint8_t instance_count_;

  static void on_data_dispatch_(ModbusMessage msg, uint32_t token);
  static void on_error_dispatch_(Error error, uint32_t token);

  // logging
  uint32_t last_stats_log_{0};
  uint32_t stats_log_interval_ms_{600000}; // 5 min default
  uint32_t bus_req_window_start_{0};
  uint32_t bus_req_in_window_{0};

  // ---- Bus cycle metrics (includes realtime + interval-based reads) ----
  bool     bus_cycle_active_{false};
  uint32_t bus_cycle_start_ms_{0};
  uint32_t bus_cycle_last_rx_ms_{0};
  uint32_t bus_cycle_req_count_{0};
  uint32_t bus_cycle_served_count_{0};
  uint32_t bus_cycle_enabled_count_{0};
  std::vector<uint8_t> bus_cycle_served_;  // same order as server_

  uint32_t bus_last_cycle_duration_ms_{0};
  uint32_t bus_last_cycle_req_count_{0};
  uint64_t bus_cycle_total_ms_{0};
  uint64_t bus_cycle_total_req_count_{0};
  uint32_t bus_cycle_seq_{0};

  void cycle_on_request_(uint8_t sid, uint32_t now);
  void cycle_on_rx_(uint8_t sid, uint32_t now);
  void cycle_finalize_if_done_(uint32_t now);
  
  // ---- Bus Busy metrics ----
  uint32_t bus_last_tx_ms_{0};
  uint64_t bus_busy_total_ms_{0};
  uint64_t bus_busy_window_ms_{0};
  uint32_t vv_last_log_ms_{0};				// VERY_VERBOSE read-flow throttle (avoid log spam)
  uint32_t vv_log_min_interval_ms_{250};   	// log at most 4x/sec

  void log_stats_table_(uint32_t now);
  const char *fc_to_str_(uint8_t fc) const;
  const char *type_to_str_(uint8_t t) const;
  void log_slave_register_table_(uint8_t slave_id);
  void log_all_registers_();
  void log_all_registers_(uint8_t slave_id); // nur ein Slave

  // ---- Realtime cycle (bus-level) ----
  bool realtime_cycle_active_{false};
  uint32_t realtime_cycle_start_ms_{0};
  uint32_t realtime_last_cycle_duration_ms_{0};
  uint32_t realtime_cycle_seq_{0};

  // ---- Write handling ----
  WriteState write_state_{WriteState::IDLE};

  uint8_t  write_sid_{0};
  uint16_t write_addr_{0};
  uint16_t write_value_{0};
  uint8_t  write_fc_{0};          // FC06 or FC10
  uint16_t write_count_{1};       // number of registers written
  std::vector<uint16_t> write_values_;  // für FC16
};

}  // namespace modbus_register
}  // namespace esphome