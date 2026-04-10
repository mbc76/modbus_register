# Modbus Register
A custom ESPHome component for reading any Modbus register and storing the values ​​in a register table.
Unlike ESPHome's built-in Modbus implementation, this component focuses on a real-time state machine rather than time-based register retrieval.
All Modbus interactions are ported from the eModbus Library https://github.com/eModbus/eModbus

## Functions
Continuous reading of Modbus Holding Registers, no other implementations at the moment
all register values are 16bit uint, convert to your needed values with lambda functions.
interval = none, no continuous polling, read once at startup
interval = realtime, continuous polling slave after slave and from the beginning again
interval = 60s, timebased polling reread this block after this time

Lambda functons to interact with the registers via getter API
id.(busname).get_u16(slaveaddress, registernumber);					// get unsigned 16bit 1 register, 2 bytes
id.(busname).get_i16(slaveaddress, registernumber);					// get signed 16bit 1 register, 2 bytes
id.(busname).get_u32(slaveaddress, registernumber);					// get unsigned 32bit 2 register, 4 bytes
id.(busname).get_i32(slaveaddress, registernumber);					// get signed 32bit 2 register, 4 bytes
id.(busname).get_u64(slaveaddress, registernumber);					// get unsigned 64bit 4 register, 8 bytes
id.(busname).get_i64(slaveaddress, registernumber);					// get signed 64bit 4 register, 8 bytes
id.(busname).get_float(slaveaddress, registernumber);				// get float 32bit 2 register, 4 bytes
id.(busname).get_double(slaveaddress, registernumber);				// get double float 64bit 4 register, 8 bytes
id.(busname).get_bool_u16(slaveaddress, registernumber);			// get true/false from 16 bit register
id.(busname).get_bool_u32(slaveaddress, registernumber);			// get true/false from 32 bit register
id.(busname).get_bool_u16(slaveaddress, registernumber, true value, false value);	// get true/false from 16 bit register, define own true/false value
id.(busname).get_bool_u32(slaveaddress, registernumber, true value, false value);	// get true/false from 32 bit register, define own true/false value

Lambda functons to interact with the registers via setter API
id.(busname).write_u16(slaveaddress, registernumber, value);		// write unsigned 16bit 1 register, 2 bytes
id.(busname).write_i16(slaveaddress, registernumber, value);		// write signed 16bit 1 register, 2 bytes
id.(busname).write_u32(slaveaddress, registernumber, value);		// write unsigned 32bit 2 register, 4 bytes
id.(busname).write_i32(slaveaddress, registernumber, value);		// write signed 32bit 2 register, 4 bytes
id.(busname).write_u64(slaveaddress, registernumber, value);		// write unsigned 64bit 4 register, 8 bytes
id.(busname).write_i64(slaveaddress, registernumber, value);		// write signed 64bit 4 register, 8 bytes
id.(busname).write_float(slaveaddress, registernumber, value);		// write float 32bit 2 register, 4 bytes
id.(busname).write_double(slaveaddress, registernumber, value);		// write double float 64bit 4 register, 8 bytes


## Installation and configuration
with YAML definitions

### Automatically 
1. YAML definition
external_components:
  - source:
      type: git
      url: https://github.com/mbc76/modbus_register
    components: [ modbus_register ]
	
### Manually
1. copy `modbus_register` file to:
config/esphome/custom_components/modbus_register/
									
2. YAML definition									
external_components:
  - source:
      type: local
      path: ./components

## Configuration
1. define UARTs for Modbus RTU Comunication
uart:
  - id: ser1                  		# Modbus0 linkes Modul
    tx_pin: GPIO16            		# GPIO16 schwarz auf TX Modul
    rx_pin: GPIO18            		# GPIO18 weiss auf RX Modul
    baud_rate: 115200
    stop_bits: 2
    parity: NONE
    rx_buffer_size: 512
    #debug:
    #  direction: RX           		 # BOTH, RX, TX
      
  - id: ser2                  		# Modbus1 rechtes Modul
    tx_pin: GPIO15            		# GPIO15 Gelb TX Modul
    rx_pin: GPIO02            		# GPIO02 Grün RX Modul
    baud_rate: 115200
    stop_bits: 2
    parity: NONE
    rx_buffer_size: 512
    #debug:
    #  direction: RX          		 # BOTH, RX, TX

2. define Modbus busses
modbus_register:
  - id: left                  		# BUS Name
    uart_id: ser1             		# UART Name from UART YAML Part
    rts_pin: -1               		# auto half duplex
    max_register_request: 20  		# max:29, best 10-20
    bus_delay: 10ms            		# globaler Inter-Frame-Delay (userInterval)
    bus_timeout: 1000ms        		# eModbus setTimeout()
    bus_idswitch_delay: 0ms   		# Extra-Delay bei Slave-Wechsel
  
  - id: right                 		# BUS Name
    uart_id: ser2             		# UART Name from UART YAML Part
    rts_pin: -1               		# auto half duplex
    max_register_request: 20  		# max:29, best 10-20
    bus_delay: 10ms            		# globaler Inter-Frame-Delay (userInterval)
    bus_timeout: 1000ms        		# eModbus setTimeout()
    bus_idswitch_delay: 0ms   		# Extra-Delay bei Slave-Wechsel

3. define Slaves with Registers
modbus_register:
  - id: left                  		# BUS Name
    uart_id: ser1             		# UART Name from UART YAML Part
	...
      - address: 1					# Slave Modbus Address ID
        registers:					# start registerblocks
          - start: 0				# with start address 0
            count: 207				# number of registers
            interval: none			# interval none = no continuous polling, read once at startup
            function: holding		# function code holding 
          - start: 126				# with start address 126
            count: 3				# to address 128
            interval: 60s			# interval = timebased polling 
            function: holding		# function code holding 
          - start: 129				# with start address 126
            count: 2				# number of registers
            interval: realtime		# interval realtime = continuous polling
            function: holding		# function code holding 
          - start: 135				# with start address 126
            count: 3				# number of registers
            interval: 60s			# interval = timebased polling 
            function: holding		# function code holding 
          - start: 138				# with start address 126
            count: 8				# number of registers
            interval: 60s			# interval = timebased polling 
            function: holding		# function code holding 
          - start: 146				# with start address 126
            count: 8				# number of registers
            interval: 60s			# interval = timebased polling 
            function: holding		# function code holding 
	
  - id: right                 		# BUS Name
    uart_id: ser2             		# UART Name from UART YAML Part
	...
      - address: 11
        registers:
          - start: 0				# with start address 0
            count: 174				# number of registers
            interval: none			# interval none = no continuous polling, read once at startup
            function: holding		# function code holding 
          - start: 126				# with start address 126
            count: 3				# number of registers
            interval: 60s			# interval = timebased polling 
            function: holding		# function code holding 
          - start: 129				# with start address 126
            count: 10				# number of registers
            interval: realtime		# interval realtime = continuous polling
            function: holding		# function code holding 
          - start: 139				# with start address 126
            count: 9				# number of registers
            interval: realtime		# interval realtime = continuous polling
            function: holding		# function code holding 
	
4. Define template sensors/switches to interact with the registers
binary_sensor:
  - platform: template
    name: Reedsensor
    device_class: window
    lambda: |-
        return id(right).get_bool_u16(11, 138, 0, 1); // get bool (slaveid,register,true,false)

number:
  - platform: template
    name: Test118
    device_id: slave01
    min_value: 0
    max_value: 65535
    step: 1
    lambda: |-
        return id(left).get_u16(1, 118);
    set_action: 
      then:
        - lambda: |-
            id(left).write_u16(1, 118, (uint16_t) x );

  - platform: template
    name: Zähler01 Korrektur
    device_id: dev_kg_heizung
    min_value: 0
    max_value: 999999
    step: 0.001
    update_interval: never
    lambda: |-
        return (id(left).get_u32(1, 138) / 1000.0f);
    set_action: 
      then:
        - lambda: |-
            id(left).write_u32(1, 191, (uint32_t) (x * 1000.0f + 0.5f) );

cover:
  - platform: template
    name: Test Rollo
    device_class: shutter
    has_position: true
    lambda: |-
      uint16_t raw = id(left).get_u16(1, 120);
      if (raw >= 1000) raw -= 1000;
      if (raw > 100) return {};         // ungültig → nichts publishen
      if (raw <= 2)   return COVER_OPEN;     // Toleranz
      if (raw >= 98)  return COVER_CLOSED;   // Toleranz
      return (100.0f - raw) / 100.0f;   // Gerät: 0 offen .. 100 zu HA:    0 geschlossen .. 1 offen
    open_action:
      - lambda: |-
          id(left).write_u16(1, 121, 0);
    close_action:
      - lambda: |-
          id(left).write_u16(1, 121, 100);
    stop_action:
      - lambda: |-
          id(left).write_u16(1, 121, 999);
    position_action:
      - lambda: |-
          float p = pos;
          if (p < 0.0f) p = 0.0f;
          if (p > 1.0f) p = 1.0f;
          uint16_t target = (uint16_t)((1.0f - p) * 100.0f + 0.5f); // invertieren: HA → Gerät
          id(left).write_u16(1, 121, target);

switch:
  - platform: template
    name: Fenstersteckdose links
    device_id: dev_eg_wohnzimmer
    device_class: outlet
    lambda: |-
      return id(right).get_bool_u16(14, 25);
    turn_on_action:
      - lambda: |-
          id(right).write_u16(14, 25, 1);
    turn_off_action:
      - lambda: |-
          id(right).write_u16(14, 25, 0);


5. Optionally, define BUS Control Sensors and switches
select:
  - platform: logger
    name: "Debug Level"
  - platform: template
    name: "Debug Level"
    device_id: master
    options: ["ERROR","WARN","INFO","DEBUG","VERBOSE","VERY_VERBOSE"]
    restore_value: true
    initial_option: "INFO"
    optimistic: True
    on_value:
      then:
        - if:
            condition:
              lambda: 'return x == "ERROR";'
            then:
              - logger.set_level:
                  tag: modbus_register
                  level: ERROR
        - if:
            condition:
              lambda: 'return x == "WARN";'
            then:
              - logger.set_level:
                  tag: modbus_register
                  level: WARN
        - if:
            condition:
              lambda: 'return x == "INFO";'
            then:
              - logger.set_level:
                  tag: modbus_register
                  level: INFO
        - if:
            condition:
              lambda: 'return x == "DEBUG";'
            then:
              - logger.set_level:
                  tag: modbus_register
                  level: DEBUG
        - if:
            condition:
              lambda: 'return x == "VERBOSE";'
            then:
              - logger.set_level:
                  tag: modbus_register
                  level: VERBOSE
        - if:
            condition:
              lambda: 'return x == "VERY_VERBOSE";'
            then:
              - logger.set_level:
                  tag: modbus_register
                  level: VERY_VERBOSE

sensor:
  - platform: template
    name: Bus0 Performance
    device_id: master
    update_interval: 1s
    filters: 
      - delta: 5
    unit_of_measurement: rpm
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_bus_requests_per_min();
  - platform: template
    name: Bus0
    device_id: master
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: devices
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_slave_count();
  - platform: template
    name: Bus0 Cycle
    device_id: master
    update_interval: 1s
    filters: 
      - delta: 5
    unit_of_measurement: ms
    accuracy_decimals: 0
    lambda: |-
      return (float) id(left).get_bus_last_cycle_duration_ms();

  - platform: template
    name: Bus1 Performance
    device_id: master
    update_interval: 1s
    filters: 
      - delta: 5
    unit_of_measurement: rpm
    accuracy_decimals: 0
    lambda: |-
      return id(right).get_bus_requests_per_min();
  - platform: template
    name: Bus1
    device_id: master
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: devices
    accuracy_decimals: 0
    lambda: |-
      return id(right).get_slave_count();
  - platform: template
    name: Bus1 Cycle
    device_id: master
    update_interval: 1s
    filters: 
      - delta: 25
    unit_of_measurement: ms
    accuracy_decimals: 0
    lambda: |-
      return (float) id(right).get_bus_last_cycle_duration_ms();

  - platform: template
    name: Performance
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: rpm
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_slave_requests_per_min(1);
  - platform: template
    name: Writes
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: writes
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_slave_write_count(1);
  - platform: template
    name: Errors
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: req
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_slave_error_count(1);
  - platform: template
    name: Errors Consecutive
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: req
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_slave_consecutive_errors(1);
  - platform: template
    name: Last OK Age
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: s
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_slave_last_ok_age(1);
  - platform: template
    name: Cycletime
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: ms
    accuracy_decimals: 1
    lambda: |-
      return (float) id(left).get_slave_last_cycle_duration_ms(1);

  - platform: template
    name: Digitale Eingänge
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: pins
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_u16(1,0);
  - platform: template
    name: Digitale Ausgänge
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: pins
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_u16(1,20);
  - platform: template
    name: Analoge Eingänge
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: pins
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_u16(1,40);
  - platform: template
    name: Analoge Ausgänge
    device_id: slave01
    update_interval: 1s
    filters: 
      - delta: 1
    unit_of_measurement: pins
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_u16(1,60);
  - platform: template
    name: Laufzeit
    device_id: slave01
    update_interval: 60s
    filters: 
      - delta: 1
    unit_of_measurement: s
    accuracy_decimals: 0
    lambda: |-
      return id(left).get_u32(1,127);

text_sensor:
  - platform: uptime
    name: "mbMaster Laufzeit"
    format:
      separator: " "
      days: "D"
      expand: True
    device_id: master

  - platform: template
    name: Disable Reason
    update_interval: 60s
    device_id: slave01
    lambda: |-
      return id(left).get_slave_disable_reason(1);
  - platform: template
    name: Version
    device_id: slave01
    lambda: |-
      return { id(left).get_custom_version(1, 68) };
  - platform: template
    name: Laufzeit
    device_id: slave01
    lambda: |-
      return id(left).get_custom_runtime_dhms(1, 127);

switch:
  - platform: template
    name: Slave01
    lambda: |-
      return id(left).is_slave_enabled(1);
    turn_on_action:
      - lambda: |-
          id(left).set_slave_enabled(1, true);
    turn_off_action:
      - lambda: |-
          id(left).set_slave_enabled(1, false);
  - platform: template
    name: Slave11
    lambda: |-
      return id(right).is_slave_enabled(11);
    turn_on_action:
      - lambda: |-
          id(right).set_slave_enabled(11, true);
    turn_off_action:
      - lambda: |-
          id(right).set_slave_enabled(11, false);

  - platform: template
    name: Konfiguriert
    device_id: slave01
    lambda: |-
      return id(left).get_bool_u16(1, 129);
    turn_on_action:
      - lambda: |-
          id(left).write_u16(1, 159, 1);
    turn_off_action:
      - lambda: |-
          id(left).write_u16(1, 159, 0);


## Support / Fehler melden

Probleme, Fragen oder Feature‑Wünsche bitte über GitHub melden:

➡️ https://github.com/mbc76/modbus_register/issues

---

## Entwicklung

Pull Requests und Verbesserungen sind willkommen.

---

## Lizenz

MIT License