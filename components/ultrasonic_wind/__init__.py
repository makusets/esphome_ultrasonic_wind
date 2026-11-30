import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import esp32, spi
from esphome.components.esp32.const import VARIANT_ESP32C6
from esphome.const import CONF_ID, CONF_SPI_ID

DEPENDENCIES = ["esp32", "spi"]

ultrasonic_wind_ns = cg.esphome_ns.namespace("ultrasonic_wind")
UltrasonicWind = ultrasonic_wind_ns.class_("UltrasonicWind", cg.PollingComponent)


def validate_echo_window(config):
    if config["blanking_us"] >= config["echo_timeout_us"]:
        raise cv.Invalid("blanking_us must be less than echo_timeout_us")
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(UltrasonicWind),
            cv.GenerateID(CONF_SPI_ID): cv.use_id(spi.SPIComponent),
            cv.Optional("south_to_north_only", default=False): cv.boolean,
            cv.Optional("measure_east_west", default=True): cv.boolean,
            cv.Optional("burst_pulses", default=8): cv.int_range(min=1, max=63),
            cv.Optional("lna_gain", default=20): cv.enum(
                {15: 0, 10: 1, 20: 2, 12.5: 3}, float=True
            ),
            cv.Optional("bandpass_config", default=0x06): cv.int_range(min=0, max=255),
            cv.Optional("logamp_config", default=0x30): cv.int_range(min=0, max=255),
            cv.Optional("echo_threshold", default=7): cv.int_range(min=0, max=15),
            cv.Optional("zero_cross_config", default=0): cv.int_range(min=0, max=63),
            cv.Optional("blanking_us", default=100): cv.int_range(min=0, max=100000),
            cv.Optional("echo_timeout_us", default=5000): cv.int_range(min=1, max=100000),
            cv.Optional("quiet_time_ms", default=10): cv.int_range(min=1, max=1000),
        }
    ).extend(cv.polling_component_schema("5s")),
    esp32.only_on_variant(supported=[VARIANT_ESP32C6]),
    validate_echo_window,
)

FINAL_VALIDATE_SCHEMA = spi.final_validate_device_schema(
    "ultrasonic_wind", require_mosi=True, require_miso=True
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_spi_parent(await cg.get_variable(config[CONF_SPI_ID])))
    cg.add(var.set_south_to_north_only(config["south_to_north_only"]))
    cg.add(var.set_measure_east_west(config["measure_east_west"]))
    cg.add(var.set_burst_pulses(config["burst_pulses"]))
    cg.add(
        var.set_receiver_config(
            config["lna_gain"],
            config["bandpass_config"],
            config["logamp_config"],
            config["echo_threshold"],
            config["zero_cross_config"],
        )
    )
    cg.add(
        var.set_timing(
            config["blanking_us"], config["echo_timeout_us"], config["quiet_time_ms"]
        )
    )
