import voluptuous as vol

import esphome.codegen as cg
from esphome.components import binary_sensor, socket, uart
from esphome.components.const import CONF_ALLOWED_IPS, CONF_ROLE
import esphome.config_validation as cv
from esphome.const import CONF_BUFFER_SIZE, CONF_ID, CONF_PORT
from esphome.core import CORE, TimePeriodMilliseconds
import esphome.final_validate as fv
from esphome.types import ConfigType

CODEOWNERS = ["@ABrocksdorff"]

DEPENDENCIES = ["network", "uart"]
DOMAIN = "gcodestreamer"
AUTO_LOAD = ["socket", "binary_sensor"]

# esphome/const.py is frozen; these keys are local to this component.
CONF_PRINTER_TIMEOUT = "printer_timeout"
CONF_BOOT_GCODE = "boot_gcode"
CONF_CONNECT_GCODE = "connect_gcode"
CONF_DISCONNECT_GCODE = "disconnect_gcode"

# MAX_COMMAND_LENGTH and MAX_SAFETY_LINES in gcodestreamer.h. A queued safety line
# must fit the 80-byte command slot, and 8 lines plus the M110 reset always fit the
# smallest queue (buffer_size 16), so queue_push_() can never drop or truncate one.
MAX_GCODE_LINE_LENGTH = 80
MAX_SAFETY_LINES = 8

# A line is queued verbatim, so \n, \r and NUL would break the
# N<line><text>*<checksum> framing on the wire. ByteLength bounds the UTF-8 bytes,
# which is what the C++ strlen() of the string literal measures.
GCODE_LINE_SCHEMA = cv.All(
    cv.string_strict,
    cv.Length(min=1),
    cv.ByteLength(max=MAX_GCODE_LINE_LENGTH),
    vol.Match(
        r"[^\n\r\x00]*\Z",
        msg="GCode line cannot contain a newline, carriage return or NUL byte",
    ),
)

GCODE_LIST_SCHEMA = cv.All(
    cv.ensure_list(GCODE_LINE_SCHEMA),
    cv.Length(max=MAX_SAFETY_LINES),
)

# How long the printer may stay silent before the last line is re-sent. The
# bounds are a TimePeriod range, not cv.int_range: the validated value is a
# TimePeriodMilliseconds, which an integer range can never match.
PRINTER_TIMEOUT_SCHEMA = cv.All(
    cv.positive_time_period_milliseconds,
    cv.Range(
        min=TimePeriodMilliseconds(seconds=1),
        max=TimePeriodMilliseconds(seconds=900),
    ),
)

gcodestreamer_ns = cg.esphome_ns.namespace("gcodestreamer")
GCodeStreamer = gcodestreamer_ns.class_(
    "GCodeStreamer",
    binary_sensor.BinarySensor,
    cg.Component,
    uart.UARTDevice,
)
SendLine = gcodestreamer_ns.struct("SendLine")

CONFIG_SCHEMA = cv.All(
    binary_sensor.binary_sensor_schema(GCodeStreamer)
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(
        cv.Schema(
            {
                cv.Optional(CONF_PORT, default=1212): cv.port,
                # Same control as the uart_tcp/tcp_uart servers; unset means every
                # peer, which is what the port has always done.
                cv.Optional(CONF_ALLOWED_IPS): socket.IPV4_ALLOW_SCHEMA,
                cv.Optional(CONF_BUFFER_SIZE, default=32): cv.int_range(
                    min=16, max=128
                ),
                cv.Optional(
                    CONF_PRINTER_TIMEOUT, default=TimePeriodMilliseconds(seconds=10)
                ): PRINTER_TIMEOUT_SCHEMA,
                # Nothing is sent at boot or on connect unless the user asks for
                # it: homing at power-on is a choice, not a default.
                cv.Optional(CONF_BOOT_GCODE, default=[]): GCODE_LIST_SCHEMA,
                cv.Optional(CONF_CONNECT_GCODE, default=[]): GCODE_LIST_SCHEMA,
                # Required: what the printer is told when a client drops is a
                # safety decision only the operator can make.
                cv.Required(CONF_DISCONNECT_GCODE): GCODE_LIST_SCHEMA,
            }
        )
    )
    .extend(cv.COMPONENT_SCHEMA),
    # The accepted peer and the listen socket.
    socket.consume_sockets(1, "gcodestreamer", socket.SocketType.TCP),
    socket.consume_sockets(1, "gcodestreamer", socket.SocketType.TCP_LISTEN),
)


def _final_validate(config: ConfigType) -> ConfigType:
    buffer_size = config[CONF_BUFFER_SIZE]
    if CORE.is_esp8266 and buffer_size > 64:
        # 81 = MAX_COMMAND_LENGTH + 1 in gcodestreamer.h: one queue slot plus one
        # staged TCP line, times buffer_size, times two buffers.
        raise cv.Invalid(
            f"buffer_size {buffer_size} reserves {2 * buffer_size * 81} bytes of static "
            "RAM for the send queue and the TCP staging buffer; 64 is the most the "
            "ESP8266 accepts, so the rest of the firmware keeps its heap.",
            [CONF_BUFFER_SIZE],
        )

    # Two listeners cannot both serve one port. Only uart_tcp, tcp_uart and
    # gcodestreamer are compared here, not other listeners such as api.
    port = config[CONF_PORT]
    full_config = fv.full_config.get()
    servers = [
        *full_config.get("uart_tcp", []),
        *full_config.get("tcp_uart", []),
    ]
    if any(conf[CONF_ROLE] == "server" and conf[CONF_PORT] == port for conf in servers):
        raise cv.Invalid(
            f"Port {port} is already the listen port of a uart_tcp or tcp_uart server.",
            [CONF_PORT],
        )
    return config


FINAL_VALIDATE_SCHEMA = cv.All(
    uart.final_validate_device_schema(
        "gcodestreamer", require_rx=True, require_tx=True
    ),
    _final_validate,
)


async def to_code(config: ConfigType) -> None:
    socket.require_tcp_listener()
    cg.add_define("GCODSTREAMER_BUFFER_SIZE", config[CONF_BUFFER_SIZE])
    # BSS arrays sized by that define: nothing is allocated at setup(), and an
    # oversized buffer_size fails at link time rather than on the device.
    queue = cg.static_buffer(config[CONF_ID], SendLine, "GCODSTREAMER_BUFFER_SIZE")
    rx_buf = cg.static_buffer(
        config[CONF_ID],
        cg.char,
        f"GCODSTREAMER_BUFFER_SIZE * ({gcodestreamer_ns}::MAX_COMMAND_LENGTH + 1)",
    )
    var = await binary_sensor.new_binary_sensor(
        config,
        config[CONF_PORT],
        queue,
        rx_buf,
        config[CONF_PRINTER_TIMEOUT],
    )
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    socket.add_ipv4_allow(var.set_allow, config.get(CONF_ALLOWED_IPS), config[CONF_ID])
    # The lists become braced string-literal initializers; the C++ side stores only
    # their pointers, which have static lifetime.
    cg.add(var.set_boot_gcode(config[CONF_BOOT_GCODE]))
    cg.add(var.set_connect_gcode(config[CONF_CONNECT_GCODE]))
    cg.add(var.set_disconnect_gcode(config[CONF_DISCONNECT_GCODE]))
