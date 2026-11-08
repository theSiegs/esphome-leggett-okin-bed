"""Position-estimate cover for one motor of a leggett_bed.

The engine times every run of the motor from the frames it actually sends (the
move action, covers, stop, stop_motor, Flat, link loss), so the cover follows
all of them, not only the moves it started itself.
"""

import esphome.codegen as cg
from esphome.components import cover
import esphome.config_validation as cv

from .. import LeggettBed, leggett_bed_ns

CONF_LEGGETT_BED_ID = "leggett_bed_id"
CONF_MOTOR = "motor"
CONF_UP_DURATION = "up_duration"
CONF_DOWN_DURATION = "down_duration"
CONF_ENDSTOP_MARGIN = "endstop_margin"

LeggettBedCover = leggett_bed_ns.class_("LeggettBedCover", cover.Cover, cg.Component)
Motor = leggett_bed_ns.enum("Motor")
MOTORS = {
    "head": Motor.MOTOR_HEAD,
    "feet": Motor.MOTOR_FEET,
    "pillow": Motor.MOTOR_PILLOW,
    "lumbar": Motor.MOTOR_LUMBAR,
}

CONFIG_SCHEMA = (
    cover.cover_schema(LeggettBedCover)
    .extend(
        {
            cv.GenerateID(CONF_LEGGETT_BED_ID): cv.use_id(LeggettBed),
            cv.Required(CONF_MOTOR): cv.enum(MOTORS, lower=True),
            # Measured full travel, empty bed (open = up, close = down).
            cv.Required(CONF_UP_DURATION): cv.positive_time_period_milliseconds,
            cv.Required(CONF_DOWN_DURATION): cv.positive_time_period_milliseconds,
            # Extra hold when sent all the way, so the motor reaches its limit.
            cv.Optional(CONF_ENDSTOP_MARGIN, default="3s"): cv.positive_time_period_milliseconds,
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    var = await cover.new_cover(config)
    await cg.register_component(var, config)
    parent = await cg.get_variable(config[CONF_LEGGETT_BED_ID])
    up_ms = config[CONF_UP_DURATION].total_milliseconds
    down_ms = config[CONF_DOWN_DURATION].total_milliseconds
    cg.add(var.set_parent(parent))
    cg.add(var.set_motor(config[CONF_MOTOR]))
    cg.add(var.set_travel(up_ms, down_ms))
    cg.add(var.set_endstop_margin(config[CONF_ENDSTOP_MARGIN].total_milliseconds))
    cg.add(parent.set_travel(config[CONF_MOTOR], up_ms, down_ms))
