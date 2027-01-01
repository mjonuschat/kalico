# Test what the phase_stepping host module does with the answers of the
# micro-controller and the driver. test_phase_stepping_run.py tests the
# motion, in real Kalico runs.
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
import logging
from contextlib import nullcontext
from types import SimpleNamespace

import pytest
from tmc_setup import config, make_current_helper, make_fields

from klippy import chelper
from klippy.extras import phase_math
from klippy.extras import phase_stepping as ps_mod
from klippy.gcode import CommandError, GCodeCommand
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
    """A phase stepper, connected, with its motor on and in normal mode."""

    def __init__(self, has_feature=True, kin=CartKinematics, **options):
        self.mcu = FakeMCU(has_feature)
        self.log = self.mcu.log
        self.commands = {}
        # (clock to send by, words)
        self.segments = []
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
        self.driver = self.ps.tmc

    def add(
        self,
        name,
        driver="tmc5160",
        software=False,
        chain_len=1,
        inverted=False,
        hold_current=None,
        before_connect=lambda: None,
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
        ps.syncemitter_queue_msg = self._queue_msg
        self.printer.objects[section] = ps
        ps._build_config()
        before_connect()
        ps._handle_connect()
        return ps

    def fan_registers(self):
        self.printer.register_event_handler(
            "gcode:request_restart",
            lambda print_time: self.log.append(("fan off", print_time)),
        )

    def _register_command(self, cmd, key, value, func, desc=None):
        self.commands[cmd, value] = func

    def _queue_msg(self, emitter, clock, data, count):
        self.segments.append((clock, data))

    def command(self, cmd, stepper="stepper_x", **params):
        output = SimpleNamespace(respond_info=None, respond_raw=None)
        gcmd = GCodeCommand(output, cmd, cmd, params, None, None)
        self.commands[cmd, stepper](gcmd)

    def fire(self, event, *args):
        for cb in self.printer.event_handlers.get(event, []):
            cb(*args)

    def switch_motor(self, on):
        self.motor_on = on
        for cb in self.enable_callbacks:
            cb(1.0, on)

    def finish_command(self):
        """What waits for the end of the G-code command runs."""
        callbacks, self.reactor.callbacks = self.reactor.callbacks, []
        for cb in callbacks:
            cb(0.0)

    def gaps(self):
        """The ticks between segments that follow each other."""
        return [
            following - (clock + words[3])
            for (clock, words), (following, _) in zip(
                self.segments, self.segments[1:]
            )
        ]

    def sent(self, *names):
        return [entry[0] for entry in self.log if entry[0] in names]

    def move(self, start, duration=0.3):
        """Accelerate from rest and stop again."""
        t = duration / 3.0
        ffi_lib.trapq_append(
            self.ps.stepper.trapq,
            *(start, t, t, t),
            *(0.0, 0.0, 0.0),
            *(1.0, 0.0, 0.0),
            *(0.0, 100.0, 100.0 / t),
        )

    def flush(self, until):
        self.ps._flush(0.0, until)


def entered(**options):
    rig = Rig(**options)
    rig.normal = rig.driver.state()
    rig.ps.enter()
    return rig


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


def test_an_earlier_run_still_in_phase_mode_is_stopped():
    # Kalico can end without a word. Starting again would shut the mcu down.
    assert Rig().mcu.restart_cmds == ["phase_stepper_stop oid=1"]


# The correction

SAVED = dict(
    correction_rising="1:0.015:-3.11, 4:0.0292:-0.039:30:60",
    correction_falling="2:0.03:1.0:80:120, 4:0.01:0.5",
)


def on_the_mcu(rig, motor=None):
    """[(table, fade)] after all messages, for a rising and a falling phase"""
    tables, fades = [[None] * 1024, [None] * 1024], [None, None]
    oid = (motor or rig.ps).oid
    for name, *args in rig.log:
        if args[:1] != [oid]:
            continue
        if name == "phase_stepper_set_correction":
            _, falling, offset, data = args
            for i in range(0, len(data), 2):
                tables[falling][offset + i // 2] = int.from_bytes(
                    data[i : i + 2], "little", signed=True
                )
        elif name == "phase_stepper_set_fade":
            fades[args[1]] = tuple(args[2:])
    return list(zip(tables, fades))


def expected(rising=(), falling=()):
    result = []
    for terms in (rising, falling):
        fade = (0,) * 6
        for h, size, angle, *speeds in terms:
            if speeds:
                per_mm = 16.0 / STEP
                speeds = [v * per_mm for v in speeds]
                fade = phase_math.encode_fade(h, size, angle, *speeds, MCU_FREQ)
        always = [term for term in terms if len(term) == 3]
        result.append((phase_math.build_correction_table(always), fade))
    return result


SAVED_STATE = expected(
    [(1, 0.015, -3.11), (4, 0.0292, -0.039, 30.0, 60.0)],
    [(2, 0.03, 1.0, 80.0, 120.0), (4, 0.01, 0.5)],
)


def test_a_correction_that_was_off_is_restored_as_off():
    # as after a failed calibration
    rig = Rig(**SAVED)
    rig.command("SET_PHASE_STEPPING", CORRECTION="0")
    before = rig.ps.get_correction_state()
    term = phase_math.Term(1, 0.02, 0.0, None)
    rig.ps.set_correction(phase_math.Correction([term], []))
    assert on_the_mcu(rig) == expected([(1, 0.02, 0.0)])
    rig.ps.set_correction(*before)
    assert on_the_mcu(rig) == expected()
    assert rig.ps.get_status(0.0)["correction"] == "off"


def test_the_command_for_all_motors_and_for_one():
    rig = Rig(**SAVED)
    motors = [
        rig.ps,
        rig.add("stepper_y", correction_rising="2:0.01:0.5"),
        rig.add("stepper_z"),
    ]
    corrected = [SAVED_STATE, expected([(2, 0.01, 0.5)]), expected()]

    def states():
        return [on_the_mcu(rig, motor) for motor in motors]

    def status():
        return [motor.get_status(0.0)["correction"] for motor in motors]

    assert (states(), status()) == (corrected, ["on", "on", "none"])
    rig.log.clear()
    rig.command("SET_PHASE_STEPPING", None, CORRECTION="0")
    assert rig.log[0] == ("wait_moves",)
    assert (states(), status()) == ([expected()] * 3, ["off", "off", "none"])
    rig.command("SET_PHASE_STEPPING", None, CORRECTION="1")
    assert (states(), status()) == (corrected, ["on", "on", "none"])
    rig.command("SET_PHASE_STEPPING", "stepper_y", CORRECTION="0")
    corrected[1] = expected()
    assert (states(), status()) == (corrected, ["on", "off", "none"])


def test_without_a_correction_an_earlier_one_is_cleared():
    # the mcu keeps it when only the host restarts
    rig = Rig()
    assert on_the_mcu(rig) == expected()
    for stepper in ("stepper_x", None):
        with pytest.raises(CommandError, match="no correction"):
            rig.command("SET_PHASE_STEPPING", stepper, CORRECTION="1")


def test_saved_values_read_back_the_same():
    ps, saved = Rig(**SAVED).ps, {}
    ps.save_correction(
        SimpleNamespace(set=lambda section, o, v: saved.update({o: v}))
    )
    assert len(saved) == 2 and ps.get_correction_state()[0] is not None
    assert (
        Rig(**saved).ps.get_correction_state()[0]
        == ps.get_correction_state()[0]
    )


def test_a_bad_correction_names_its_option_and_section():
    with pytest.raises(
        configparser.Error, match="correction_rising.*stepper_x.*17"
    ):
        Rig(correction_rising="17:0.01:0")


# Entering and leaving


@pytest.mark.parametrize("inverted", [False, True])
def test_the_phase_starts_at_the_driver_s_step_counter(inverted):
    rig = entered(inverted=inverted)
    ((_, _, position),) = [
        entry for entry in rig.log if entry[0] == "phase_stepper_start"
    ]
    assert position == 100 * 256
    # MSCNT falls as the position rises, unless the motor is inverted
    step = rig.ps._to_phase(STEP) - rig.ps._to_phase(0.0)
    assert step == (16 if inverted else -16)


def test_start_and_stop_keep_their_place_between_the_register_writes():
    ps = Rig().ps
    for command in (ps.start_cmd, ps.stop_cmd, ps.stop_query_cmd):
        assert command.cq == "driver queue"


def test_entering_and_leaving_wait_until_the_shaper_is_done():
    rig = Rig()
    rig.ps.ffi_lib = SimpleNamespace(
        itersolve_get_gen_steps_post_active=lambda sk: 0.05
    )
    for change, then in (
        (rig.ps.enter, "MSCNT"),
        (rig.ps.leave, "phase_stepper_stop"),
    ):
        rig.log.clear()
        change()
        assert rig.log[:3] == [("dwell", 0.05), ("wait_moves",), ("flush",)]
        assert rig.log[3][0] == then


def test_the_first_move_starts_early_with_a_shaper():
    rig = Rig()
    # A shaper moves the motor up to the flush delay before the move
    rig.last_move_time, rig.flush_delay = 5.0, 0.1
    # A move in normal mode is not sent again as segments
    rig.move(4.0)
    rig.ps.enter()
    rig.move(4.95)
    rig.flush(6.0)
    assert rig.segments[0][0] == int(4.95 * MCU_FREQ)


def test_no_entry_while_the_motor_is_off():
    rig = Rig()
    rig.motor_on = False
    rig.log.clear()
    with pytest.raises(CommandError, match="not enabled"):
        rig.ps.enter()
    assert not rig.sent("phase_stepper_start", "GCONF", "IHOLD_IRUN")


# One failure: the write may have reached the driver although it failed
@pytest.mark.parametrize("failures", [1, 99])
def test_a_failed_entry_is_undone(failures):
    rig = Rig()
    before = rig.driver.state()
    rig.driver.failures = failures
    with pytest.raises(CommandError, match="GCONF"):
        rig.ps.enter()
    assert rig.ps.mode == "step_dir" and rig.driver.state() == before
    assert rig.sent("phase_stepper_start", "phase_stepper_stop", "GCONF") == [
        "phase_stepper_start",
        "phase_stepper_stop",
        *(["GCONF"] if failures == 1 else []),
    ]
    assert rig.log[-1][0] == "IHOLD_IRUN"


def test_a_failed_exit_still_restores_the_current():
    rig = entered()
    rig.driver.failures = 1
    with pytest.raises(CommandError, match="GCONF"):
        rig.ps.leave()
    assert rig.ps.mode == "step_dir" and rig.driver.state() == rig.normal
    assert rig.log[-1][0] == "IHOLD_IRUN"


def test_lost_steps_are_noticed_on_leaving(caplog):
    # at 16 microsteps, half a microstep are 8 units
    for mscnt, lost in ((92, False), (108, False), (91, True), (109, True)):
        rig = entered()
        rig.driver.mscnt = mscnt
        caplog.clear()
        with caplog.at_level(logging.WARNING):
            rig.ps.leave()
        assert len(caplog.records) == lost
        if lost:
            assert "MSCNT %d, expected 100" % mscnt in caplog.text


@pytest.mark.parametrize(
    "event,at_once", [("motor off", False), ("homing", True), ("restart", True)]
)
def test_when_the_motor_leaves(event, at_once):
    rig = entered()
    # Lost steps do not keep it from leaving
    rig.driver.mscnt = 300
    rails = SimpleNamespace(
        get_steppers=lambda: [rig.ps.stepper], get_endstops=lambda: []
    )
    if event == "motor off":
        rig.switch_motor(False)
    elif event == "homing":
        rig.fire("homing:home_rails_begin", None, [rails])
    else:
        # What waits for the end of the command would never run
        rig.fire("gcode:request_restart", 1.0)
    assert len(rig.sent("phase_stepper_stop")) == at_once
    rig.finish_command()
    assert len(rig.sent("phase_stepper_stop")) == 1
    assert not rig.printer.shutdowns


def test_a_restart_switches_outputs_off_before_the_motor_leaves():
    rig = Rig()
    # As a fan does it: registered while the config is read, here after the
    # phase stepper
    ps = rig.add("stepper_y", before_connect=rig.fan_registers)
    ps.enter()
    rig.fire("gcode:request_restart", 1.0)
    # Leaving waits, and the time of the event would be in the past
    assert rig.sent("fan off", "phase_stepper_stop") == [
        "fan off",
        "phase_stepper_stop",
    ]


def test_a_shutdown_resets_the_mode_without_messages():
    rig = entered()
    # a request that is still waiting does nothing any more
    rig.switch_motor(True)
    rig.log.clear()
    rig.fire("klippy:shutdown")
    rig.finish_command()
    assert rig.ps.mode == "step_dir" and rig.driver.state() == rig.normal
    assert rig.log == [] and not rig.printer.shutdowns


# What follows a command


def test_motor_on_enters_after_the_command():
    rig = Rig()
    rig.switch_motor(True)
    assert rig.ps.mode == "step_dir"
    rig.finish_command()
    assert rig.ps.mode == "phase"
    # on and off again in one command
    rig = Rig()
    rig.switch_motor(True)
    rig.switch_motor(False)
    rig.finish_command()
    assert rig.ps.mode == "step_dir"


def test_a_force_move_leaves_once_and_enters_after_the_command():
    rig = entered()
    for _ in range(20):  # STEPPER_BUZZ
        rig.fire("force_move:manual_move_begin", rig.ps.stepper)
        assert rig.ps.mode == "step_dir"
    assert len(rig.sent("phase_stepper_stop")) == 1
    rig.finish_command()
    assert rig.ps.mode == "phase"


@pytest.mark.parametrize("ends", [True, False])
def test_probing_with_the_motor_leaves_and_enters(ends):
    rig = Rig()
    seen = []
    # Handlers of other modules find it out of phase mode, before and after
    for event in ("homing:homing_move_begin", "homing:homing_move_end"):
        handlers = rig.printer.event_handlers.setdefault(event, [])
        at = 1 if event.endswith("begin") else 0
        handlers.insert(at, lambda hmove: seen.append(rig.ps.mode))
    rig.ps.enter()
    endstop = SimpleNamespace(get_steppers=lambda: [rig.ps.stepper])
    hmove = SimpleNamespace(get_mcu_endstops=lambda: [endstop])
    rig.fire("homing:homing_move_begin", hmove)
    if ends:
        rig.fire("homing:homing_move_end", hmove)
    else:
        # A move that failed has no end
        rig.finish_command()
    assert rig.ps.mode == "phase" and set(seen) == {"step_dir"}


def test_homing_motor_off_and_homing_in_one_macro():
    rig = Rig()
    rails = SimpleNamespace(
        get_steppers=lambda: [rig.ps.stepper], get_endstops=lambda: []
    )
    for _ in range(2):
        rig.switch_motor(False)
        rig.fire("homing:home_rails_begin", None, [rails])
        rig.switch_motor(True)
        rig.fire("homing:home_rails_end", None, [rails])
        assert rig.ps.mode == "phase"
    rig.finish_command()
    assert rig.ps.mode == "phase"


@pytest.mark.parametrize("homed", [True, False])
def test_a_failed_entry_after_homing(homed):
    rig = entered()
    rails = [
        SimpleNamespace(
            get_steppers=lambda: [rig.ps.stepper], get_endstops=lambda: []
        )
    ]
    state = SimpleNamespace(homing_successful=homed)
    rig.fire("homing:home_rails_begin", state, rails)
    rig.driver.failures = 99
    # does not hide why homing failed
    outcome = pytest.raises(CommandError, match="GCONF")
    with outcome if homed else nullcontext():
        rig.fire("homing:home_rails_end", state, rails)
    rig.finish_command()
    assert not rig.printer.shutdowns


@pytest.mark.parametrize("motor_on", [True, False])
def test_a_failure_after_the_command_shuts_down(motor_on):
    # Nobody else would hear of it
    rig = Rig() if motor_on else entered()
    rig.driver.failures = 1
    rig.switch_motor(motor_on)
    rig.finish_command()
    (message,) = rig.printer.shutdowns
    assert "GCONF" in message


# The clock of a secondary micro-controller


def test_segments_stay_joined_when_the_clock_conversion_changes():
    rig = entered()
    rig.move(1.0)
    rig.flush(1.05)
    rig.mcu.clock_adjust = 1000
    rig.flush(5.0)
    assert len(rig.segments) > 3 and not any(rig.gaps())


def test_the_words_of_a_segment():
    # Not inverted, so the coefficients are negative. The clock has more
    # than 32 bits.
    rig = entered()
    rig.last_move_time = 20.0
    rig.move(20.0)
    rig.flush(21.0)
    full_clock, words = rig.segments[0]
    _, oid, clock, ticks, _, _, start, c1, c2 = words
    assert full_clock == 20 * MCU_FREQ > 1 << 32
    assert (oid, clock) == (1, full_clock & 0xFFFFFFFF)
    # 0.1 s at 1000 mm/s^2 are 5 mm, or 640 steps of 16 units
    assert (ticks, start, c1) == (MCU_FREQ // 10, 100 * 256, 0)
    assert c2 == (1 << 32) - 5 * 128 * 16 * 256


def export(rig, *batches):
    """Each flush gets a batch of pieces: (time, duration, p0, c1). Returns
    the limits it asked for."""
    batches, limits = iter(batches), []

    def exported(sk, start, end, params, out, max_count, next_time):
        batch = next(batches)
        limits.append((params.tolerance, params.min_duration))
        for piece, values in zip(out, batch):
            piece.print_time, piece.duration, piece.p0, piece.c1 = values
            piece.c2 = 0.0
        next_time[0] = end
        return len(batch)

    rig.ps.phase_export_motion = exported
    return limits


def test_the_limits_of_the_exported_pieces():
    rig = entered()
    rig.add("stepper_y").enter()
    limits = export(rig, [])
    rig.flush(1.0)
    # a quarter of a phase unit, 16 of them for a step; and one frame for
    # each of the two motors
    assert limits == [(pytest.approx(STEP / 64), 2 / 40000)]


def test_a_piece_shorter_than_a_tick_does_not_break_the_join():
    rig = entered()
    tiny = 0.8 / MCU_FREQ
    export(
        rig,
        [(0.9, 0.1, 0.0, 100.0), (1.0, tiny, 100.0, 0.0)],
        [(1.0 + tiny, 0.1, 100.0, 100.0)],
    )
    rig.flush(1.0)
    rig.mcu.clock_adjust = 1000
    rig.flush(2.0)
    assert rig.gaps() == [0]


def test_only_the_print_time_joins_segments():
    # A real gap stays one, however few ticks it has: the conversion to
    # clocks can move by more
    rig = entered()
    gap = 2.0 / MCU_FREQ
    export(rig, [(0.9, 0.1, 0.0, 100.0), (1.0 + gap, 0.1, 100.0, 100.0)])
    rig.flush(2.0)
    assert rig.gaps() == [2]
