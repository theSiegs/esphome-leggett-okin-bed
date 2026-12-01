"""Direct BLE controller for Leggett & Platt bases with a DewertOkin CU170 receiver.

The held-key stream is generated on the ESP32 (esp_timer), so Home Assistant
only sends high-level commands and every hold has an on-device deadline.
Protocol: ha-adjustable-bed, Leggett Okin family, Prodigy CE profile.
"""

from esphome import automation
import esphome.codegen as cg
from esphome.components import binary_sensor, ble_client, sensor
from esphome.components.esp32 import add_idf_sdkconfig_option
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_TRIGGER_ID,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_LIGHT,
    DEVICE_CLASS_MOVING,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_MILLISECOND,
)

CODEOWNERS = []
DEPENDENCIES = ["ble_client"]
AUTO_LOAD = ["sensor", "binary_sensor"]
MULTI_CONF = True

CONF_BED_NUMBER = "bed_number"
CONF_FRAME_FORMAT = "frame_format"
CONF_REFRESH_INTERVAL = "refresh_interval"
CONF_RELEASE_FRAMES = "release_frames"
CONF_MAX_HOLD = "max_hold"
CONF_CU170_STOP = "cu170_stop"
CONF_REQUIRE_ENCRYPTION = "require_encryption"
CONF_PAIRING_WINDOW = "pairing_window"
CONF_GAP_WARNING = "gap_warning"
CONF_LOG_FRAMES = "log_frames"
CONF_MAX_FRAME_GAP = "max_frame_gap"
CONF_LATE_FRAMES = "late_frames"
CONF_BONDED = "bonded"
CONF_ENCRYPTED = "encrypted"
CONF_LIGHT = "light"
CONF_ALARM = "alarm"
CONF_SLEEP_TIMER = "sleep_timer"
CONF_ACTIVE = "active"
CONF_ESTIMATES_VALID = "estimates_valid"
CONF_MEMORY_HOLD = "memory_hold"
CONF_FLAT_RESET_MIN = "flat_reset_min"
CONF_ON_FLAT_COMPLETE = "on_flat_complete"
CONF_ON_HOLDS_CLEARED = "on_holds_cleared"
CONF_ON_RUN_COMPLETE = "on_run_complete"
CONF_BASE_MODE = "base_mode"
CONF_TAP_PRESS = "tap_press"
CONF_TAP_MODE = "tap_mode"

leggett_bed_ns = cg.esphome_ns.namespace("leggett_bed")
LeggettBed = leggett_bed_ns.class_("LeggettBed", cg.Component, ble_client.BLEClientNode)
FrameFormat = leggett_bed_ns.enum("FrameFormat", is_class=True)
FlatCompleteTrigger = leggett_bed_ns.class_(
    "FlatCompleteTrigger", automation.Trigger.template(cg.uint32)
)

HoldsClearedTrigger = leggett_bed_ns.class_(
    "HoldsClearedTrigger", automation.Trigger.template()
)

RunCompleteTrigger = leggett_bed_ns.class_(
    "RunCompleteTrigger",
    automation.Trigger.template(cg.std_string, cg.std_string, cg.uint32, cg.std_string),
)

BASE_MODES = {"hold": False, "tap": True}

FRAME_FORMATS = {
    "auto": FrameFormat.AUTO,
    "plain": FrameFormat.PLAIN,
    "envelope": FrameFormat.ENVELOPE,
}

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(LeggettBed),
            cv.Required(CONF_BED_NUMBER): cv.int_range(min=1, max=9),
            # auto: plain 6-byte frame when characteristic 0x1721 exists (revision 1),
            # otherwise the 8-byte E5 FE 16 envelope (revision 0).
            cv.Optional(CONF_FRAME_FORMAT, default="auto"): cv.enum(FRAME_FORMATS, lower=True),
            # CU170 stops a motor ~217 ms after the last frame; the app uses 100 ms.
            cv.Optional(CONF_REFRESH_INTERVAL, default="100ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=50), max=cv.TimePeriod(milliseconds=150)),
            ),
            cv.Optional(CONF_RELEASE_FRAMES, default=4): cv.int_range(min=1, max=10),
            cv.Optional(CONF_MAX_HOLD, default="60s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=1), max=cv.TimePeriod(seconds=60)),
            ),
            cv.Optional(CONF_CU170_STOP, default=True): cv.boolean,
            cv.Optional(CONF_REQUIRE_ENCRYPTION, default=True): cv.boolean,
            cv.Optional(CONF_PAIRING_WINDOW, default="180s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_GAP_WARNING, default="150ms"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_LOG_FRAMES, default=False): cv.boolean,
            # Hold-required presets: how long recall_memory holds the memory key.
            cv.Optional(CONF_MEMORY_HOLD, default="40s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=1), max=cv.TimePeriod(seconds=60)),
            ),
            # A Flat that ran at least this long resets every estimate to 0.
            cv.Optional(CONF_FLAT_RESET_MIN, default="45s"): cv.positive_time_period_milliseconds,
            # Preset mode of the base when nothing is stored yet; the live value
            # (set_base_mode / assume_base_mode) is kept in flash.
            cv.Optional(CONF_BASE_MODE, default="hold"): cv.enum(BASE_MODES, lower=True),
            # Tap mode: how long Flat and memory keys are pressed.
            cv.Optional(CONF_TAP_PRESS, default="1000ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=200), max=cv.TimePeriod(milliseconds=2000)),
            ),
            cv.Optional(CONF_MAX_FRAME_GAP): sensor.sensor_schema(
                unit_of_measurement=UNIT_MILLISECOND,
                accuracy_decimals=1,
                state_class=STATE_CLASS_MEASUREMENT,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
                icon="mdi:timer-alert-outline",
            ),
            cv.Optional(CONF_LATE_FRAMES): sensor.sensor_schema(
                accuracy_decimals=0,
                state_class=STATE_CLASS_MEASUREMENT,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
                icon="mdi:counter",
            ),
            cv.Optional(CONF_BONDED): binary_sensor.binary_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC, icon="mdi:link-lock"
            ),
            cv.Optional(CONF_ENCRYPTED): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_CONNECTIVITY,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_LIGHT): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_LIGHT
            ),
            # CU170 status mask indicators (alarm armed, sleep timer armed).
            cv.Optional(CONF_ALARM): binary_sensor.binary_sensor_schema(icon="mdi:alarm"),
            cv.Optional(CONF_SLEEP_TIMER): binary_sensor.binary_sensor_schema(
                icon="mdi:timer-outline"
            ),
            cv.Optional(CONF_ACTIVE): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_MOVING, icon="mdi:bed"
            ),
            cv.Optional(CONF_ESTIMATES_VALID): binary_sensor.binary_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC, icon="mdi:map-marker-check"
            ),
            cv.Optional(CONF_TAP_MODE): binary_sensor.binary_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC, icon="mdi:gesture-tap-button"
            ),
            cv.Optional(CONF_ON_RUN_COMPLETE): automation.validate_automation(
                {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(RunCompleteTrigger)}
            ),
            cv.Optional(CONF_ON_FLAT_COMPLETE): automation.validate_automation(
                {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(FlatCompleteTrigger)}
            ),
            cv.Optional(CONF_ON_HOLDS_CLEARED): automation.validate_automation(
                {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(HoldsClearedTrigger)}
            ),
        }
    )
    .extend(ble_client.BLE_CLIENT_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await ble_client.register_ble_node(var, config)

    cg.add(var.set_bed_number(config[CONF_BED_NUMBER]))
    cg.add(var.set_frame_format(config[CONF_FRAME_FORMAT]))
    cg.add(var.set_refresh_interval(config[CONF_REFRESH_INTERVAL].total_milliseconds))
    cg.add(var.set_release_frames(config[CONF_RELEASE_FRAMES]))
    cg.add(var.set_max_hold(config[CONF_MAX_HOLD].total_milliseconds))
    cg.add(var.set_use_stop_key(config[CONF_CU170_STOP]))
    cg.add(var.set_require_encryption(config[CONF_REQUIRE_ENCRYPTION]))
    cg.add(var.set_pairing_window(config[CONF_PAIRING_WINDOW].total_milliseconds))
    cg.add(var.set_gap_warning(config[CONF_GAP_WARNING].total_milliseconds))
    cg.add(var.set_log_frames(config[CONF_LOG_FRAMES]))
    cg.add(var.set_memory_hold(config[CONF_MEMORY_HOLD].total_milliseconds))
    cg.add(var.set_flat_reset_min(config[CONF_FLAT_RESET_MIN].total_milliseconds))
    cg.add(var.set_initial_tap_mode(config[CONF_BASE_MODE]))
    cg.add(var.set_tap_press(config[CONF_TAP_PRESS].total_milliseconds))

    if conf := config.get(CONF_MAX_FRAME_GAP):
        cg.add(var.set_max_frame_gap_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_LATE_FRAMES):
        cg.add(var.set_late_frames_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_BONDED):
        cg.add(var.set_bonded_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_ENCRYPTED):
        cg.add(var.set_encrypted_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_LIGHT):
        cg.add(var.set_light_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_ALARM):
        cg.add(var.set_alarm_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_SLEEP_TIMER):
        cg.add(var.set_sleep_timer_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_ACTIVE):
        cg.add(var.set_active_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_ESTIMATES_VALID):
        cg.add(var.set_estimates_valid_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_TAP_MODE):
        cg.add(var.set_tap_mode_binary_sensor(await binary_sensor.new_binary_sensor(conf)))

    for conf in config.get(CONF_ON_FLAT_COMPLETE, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(trigger, [(cg.uint32, "duration_ms")], conf)
    for conf in config.get(CONF_ON_HOLDS_CLEARED, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(trigger, [], conf)
    for conf in config.get(CONF_ON_RUN_COMPLETE, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(
            trigger,
            [(cg.std_string, "motor"), (cg.std_string, "dir"), (cg.uint32, "ms"), (cg.std_string, "cause")],
            conf,
        )

    # The frame stream runs in the esp_timer task; give it room for logging.
    add_idf_sdkconfig_option("CONFIG_ESP_TIMER_TASK_STACK_SIZE", 6144)
