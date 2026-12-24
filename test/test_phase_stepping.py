# Test what the phase_stepping host module does with the answers of the
# micro-controller and the driver.
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
from contextlib import nullcontext
from types import SimpleNamespace

import pytest
from tmc_setup import config, make_current_helper, make_fields

from klippy import chelper
from klippy.extras import phase_stepping as ps_mod
from klippy.gcode import CommandError
from klippy.kinematics.cartesian import CartKinematics
from klippy.kinematics.corexy import CoreXYKinematics

ffi_main, ffi_lib = chelper.get_ffi()

MCU_FREQ = 520000000
STEP = 1.0 / 128.0  # mm, exact in binary


class FakeCommand:
    def __init__(self, mcu, msgformat, cq=None):
        self.mcu, self.name, self.cq = mcu, msgformat.split()[0], cq

    def get_command_tag(self):
        return self.name

    def send(self, data=()):
        self.mcu.log.append((self.name, *data))


class FakeMCU:
    def __init__(self, has_feature):
        self.has_feature = has_feature
        # Commands and register writes, in order
        self.log = []
        self.oids = 0
        self.restart_cmds = []
        self.clock_adjust = 0

    def get_name(self):
        return "mcu"

    def is_fileoutput(self):
        return False

    def create_oid(self):
        self.oids += 1
        return self.oids

    def register_config_callback(self, cb):
        pass

    def add_config_cmd(self, cmd, on_restart=False):
        if on_restart:
            self.restart_cmds.append(cmd)

    def lookup_command(self, msgformat, cq=None):
        return FakeCommand(self, msgformat, cq)

    def lookup_query_command(self, msgformat, respformat, oid=None, cq=None):
        return FakeCommand(self, msgformat, cq)

    def try_lookup_command(self, msgformat):
        return self.lookup_command(msgformat) if self.has_feature else None

    def seconds_to_clock(self, seconds):
        return int(seconds * MCU_FREQ)

    def print_time_to_clock(self, print_time):
        # clock_adjust stands in for a secondary mcu's clock calibration
        return int(print_time * MCU_FREQ) + self.clock_adjust


class FakeDriver:
    def __init__(self, mcu, driver, software, chain_len):
        self.log = mcu.log
        self.mscnt = 100
        self.failures = 0
        self.fields = make_fields(driver)
        self.fields.set_field("mres", 4)
        spi = SimpleNamespace(
            get_mcu=lambda: mcu,
            get_oid=lambda: 0,
            is_software=lambda: software,
            get_command_queue=lambda: "driver queue",
        )
        self.tmc_spi = SimpleNamespace(spi=spi, chain_len=chain_len)
        self.mcu_tmc = self
        self.current_helper = make_current_helper(driver, self)

    def get_fields(self):
        return self.fields

    def get_register(self, name):
        self.log.append((name,))
        return self.mscnt

    def set_register(self, name, value, print_time=None):
        if name == "GCONF" and self.failures:
            self.failures -= 1
            raise CommandError("Unable to write tmc spi register GCONF")
        self.log.append((name, value))

    def state(self):
        """(direct mode, hold current, run current)"""
        get = self.fields.get_field
        return get("direct_mode"), get("ihold"), get("irun")


class FakeStepper:
    def __init__(self, name, inverted):
        self.name, self.inverted = name, inverted
        self.trapq = ffi_main.gc(ffi_lib.trapq_alloc(), ffi_lib.trapq_free)
        self.sk = ffi_main.gc(
            ffi_lib.cartesian_stepper_alloc(b"x"), ffi_lib.free
        )
        ffi_lib.itersolve_set_trapq(self.sk, self.trapq, STEP)

    def get_name(self):
        return self.name

    def get_mcu_position(self):
        return 0

    def get_commanded_position(self):
        return 0.0

    def get_mcu_position_offset(self):
        return 0.0

    def get_step_dist(self):
        return STEP

    def get_dir_inverted(self):
        return self.inverted, self.inverted

    def get_stepper_kinematics(self):
        return self.sk


class FakeReactor:
    def __init__(self):
        self.callbacks = []

    def register_callback(self, cb):
        self.callbacks.append(cb)


class FakePrinter:
    config_error = configparser.Error
    command_error = CommandError

    def __init__(self, objects):
        self.objects = objects
        self.event_handlers = {}
        self.shutdowns = []
        self.reactor = FakeReactor()

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def lookup_objects(self, module):
        return [(n, o) for n, o in self.objects.items() if n.startswith(module)]

    def load_object(self, config, name):
        return self.objects.get(name)

    def register_event_handler(self, event, cb):
        self.event_handlers.setdefault(event, []).append(cb)

    def get_reactor(self):
        return self.reactor

    def invoke_shutdown(self, msg):
        self.shutdowns.append(msg)


class Rig:
    """A phase stepper, configured."""

    def __init__(self, has_feature=True, kin=CartKinematics, **options):
        self.mcu = FakeMCU(has_feature)
        self.log = self.mcu.log
        self.commands = {}
        self.steppers, self.enable_callbacks = {}, []
        self.motor_on = True
        self.last_move_time = self.flush_delay = 0.0
        toolhead = SimpleNamespace(
            get_kinematics=lambda: kin.__new__(kin),
            get_last_move_time=lambda: self.last_move_time,
            dwell=lambda delay: self.log.append(("dwell", delay)),
            wait_moves=lambda: self.log.append(("wait_moves",)),
            flush_step_generation=lambda: self.log.append(("flush",)),
        )
        enable = SimpleNamespace(
            is_motor_enabled=lambda: self.motor_on,
            register_state_callback=self.enable_callbacks.append,
        )
        gcode = SimpleNamespace(
            get_mutex=nullcontext,
            register_mux_command=self._register_command,
        )
        motion_queuing = SimpleNamespace(
            get_kin_flush_delay=lambda: self.flush_delay,
            allocate_syncemitter=lambda mcu, name, alloc_stepcompress: name,
            register_flush_callback=lambda cb: None,
        )
        self.printer = FakePrinter(
            {
                "toolhead": toolhead,
                "gcode": gcode,
                "motion_queuing": motion_queuing,
                "force_move": SimpleNamespace(lookup_stepper=self.steppers.get),
                "stepper_enable": SimpleNamespace(
                    lookup_enable=lambda name: enable
                ),
            }
        )
        self.reactor = self.printer.reactor
        self.ps = self.add("stepper_x", **options)

    def add(
        self,
        name,
        driver="tmc5160",
        software=False,
        chain_len=1,
        inverted=False,
        hold_current=None,
        **values,
    ):
        self.steppers[name] = FakeStepper(name, inverted)
        section = "phase_stepping " + name
        sections = {section: values}
        if driver is not None:
            driver_section = "%s %s" % (driver, name)
            self.printer.objects[driver_section] = FakeDriver(
                self.mcu, driver, software, chain_len
            )
            sections[driver_section] = (
                {"hold_current": hold_current} if hold_current else {}
            )
        ps = ps_mod.load_config_prefix(config(self.printer, section, sections))
        self.printer.objects[section] = ps
        ps._build_config()
        return ps

    def _register_command(self, cmd, key, value, func, desc=None):
        self.commands[cmd, value] = func


# Config


@pytest.mark.parametrize(
    "options,reason",
    [
        (dict(driver=None), "no tmc5160 or tmc2240 section"),
        (dict(software=True), "must use hardware SPI"),
        (dict(chain_len=2), "daisy chain"),
        (dict(kin=SimpleNamespace), "only cartesian and corexy"),
        (dict(has_feature=False), "lacks phase stepping"),
        (dict(hold_current="0.5"), "hold_current"),
    ],
)
def test_configs_that_cannot_work_are_refused(options, reason):
    with pytest.raises(configparser.Error, match=reason):
        Rig(**options)


def test_configs_that_work():
    rig = Rig(kin=CoreXYKinematics, tick_rate=81000)
    rig.add("stepper_y", driver="tmc2240", tick_rate=81000)
    with pytest.raises(configparser.Error, match="tick_rate must be the same"):
        rig.add("stepper_z", tick_rate=40000)
