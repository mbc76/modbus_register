import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.components import uart

DEPENDENCIES = ["uart"]

modbus_register_ns = cg.esphome_ns.namespace("modbus_register")
ModbusRegister = modbus_register_ns.class_("ModbusRegister", cg.Component, uart.UARTDevice)

# ---------- Keys ----------
CONF_RTS_PIN = "rts_pin"
CONF_MAX_REGISTER_REQUEST = "max_register_request"
CONF_BUS_DELAY = "bus_delay"
CONF_BUS_TIMEOUT = "bus_timeout"
CONF_BUS_IDSWITCH_DELAY = "bus_idswitch_delay"

CONF_SERVER = "server"
CONF_SERVER_ADDRESS = "address"
CONF_REGISTERS = "registers"

CONF_START = "start"
CONF_COUNT = "count"
CONF_FUNCTION = "function"
CONF_TYPE = "type"
CONF_INTERVAL = "interval"

# ---------- Maps ----------
FUNCTIONS = {
    "holding": 3,
    "input": 4,
}

# ---------- interval validator ----------
def validate_interval(value):
    # 1) Erst versuchen: TimePeriod parsen (akzeptiert auch Strings wie "60s")
    try:
        return cv.positive_time_period_milliseconds(value)
    except cv.Invalid:
        pass
    # 2) Dann Spezialwerte akzeptieren
    if isinstance(value, str):
        v = value.lower().strip()
        if v in ("realtime", "none"):
            return v
    raise cv.Invalid("interval must be a time value (e.g. 60s), 'realtime' or 'none'")

# ---------- Schemas ----------
REGISTER_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_START): cv.positive_int,
        cv.Optional(CONF_COUNT, default=1): cv.positive_int,
        cv.Required(CONF_FUNCTION): cv.one_of(*FUNCTIONS.keys(), lower=True),
        cv.Required(CONF_INTERVAL): validate_interval,
    }
)

SERVER_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_SERVER_ADDRESS): cv.int_range(min=1, max=247),
        cv.Required(CONF_REGISTERS): cv.ensure_list(REGISTER_SCHEMA),
    }
)

CONFIG_SCHEMA = cv.ensure_list(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ModbusRegister),
            cv.Optional(CONF_RTS_PIN, default=-1): cv.int_,
            cv.Optional(CONF_MAX_REGISTER_REQUEST, default=10): cv.int_range(min=1, max=29),
            cv.Optional(CONF_BUS_DELAY, default="2ms"): cv.positive_time_period_microseconds,
            cv.Optional(CONF_BUS_TIMEOUT, default="1000ms"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_BUS_IDSWITCH_DELAY, default="2ms"): cv.positive_time_period_milliseconds,

            cv.Optional(CONF_SERVER, default=[]): cv.ensure_list(SERVER_SCHEMA),
        }
    )
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)

# ---------- Codegen ----------
async def to_code(configs):
    for conf in configs:
        var = cg.new_Pvariable(conf[CONF_ID])
        await cg.register_component(var, conf)
        await uart.register_uart_device(var, conf)

        cg.add(var.set_rts_pin(conf[CONF_RTS_PIN]))
        cg.add(var.set_max_register_request(conf[CONF_MAX_REGISTER_REQUEST]))
        cg.add(var.set_bus_delay(conf[CONF_BUS_DELAY]))
        cg.add(var.set_bus_timeout(conf[CONF_BUS_TIMEOUT]))
        cg.add(var.set_bus_idswitch_delay(conf[CONF_BUS_IDSWITCH_DELAY]))
        cg.add(var.set_bus_name(conf[CONF_ID].id))

        for srv in conf[CONF_SERVER]:
            slave_id = srv[CONF_SERVER_ADDRESS]

            for reg in srv[CONF_REGISTERS]:
                interval = reg[CONF_INTERVAL]
                if interval == "none":
                    interval_ms = 0
                elif interval == "realtime":
                    interval_ms = 0xFFFFFFFF  # UINT32_MAX
                else:
                    interval_ms = interval  # already ms

                cg.add(
                    var.add_register_block(
                        slave_id,
                        FUNCTIONS[reg[CONF_FUNCTION]],
                        reg[CONF_START],
                        reg[CONF_COUNT],
                        interval_ms,
                    )
                )
