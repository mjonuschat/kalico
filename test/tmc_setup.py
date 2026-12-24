# Real configs and current helpers of TMC drivers, without a micro-controller
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser

from klippy.configfile import ConfigWrapper
from klippy.extras import tmc, tmc2240, tmc5160

DRIVERS = {
    "tmc5160": (
        tmc5160,
        tmc5160.TMC5160CurrentHelper,
        {"sense_resistor": 0.075},
    ),
    "tmc2240": (tmc2240, tmc2240.TMC2240CurrentHelper, {"rref": 12000}),
}


def config(printer, name, sections):
    parser = configparser.RawConfigParser()
    parser.read_dict(sections)
    return ConfigWrapper(printer, parser, {}, name)


def make_fields(driver):
    module, _, _ = DRIVERS[driver]
    return tmc.FieldHelper(
        module.Fields, module.SignedFields, module.FieldFormatters
    )


def make_current_helper(driver, mcu_tmc):
    """At 0.9 A, and 0.5 A at rest as a macro can set it."""
    _, helper_class, options = DRIVERS[driver]
    section = {driver + " stepper_x": dict(options, run_current=0.9)}
    helper = helper_class(config(None, *section, section), mcu_tmc)
    helper.set_current(0.9, 0.5, 0.0)
    return helper
