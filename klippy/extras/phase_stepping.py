# TMC5160 and TMC2240 phase stepping: host module
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

from klippy import chelper
from klippy.kinematics.cartesian import CartKinematics
from klippy.kinematics.corexy import CoreXYKinematics

from .phase_math import (
    MAX_SEGMENT_TICKS,
    PHASE_UNITS,
    Q8,
    Correction,
    build_correction_table,
    encode_fade,
    encode_segment,
    format_terms,
    parse_terms,
)

DRIVER_SECTIONS = ("tmc5160", "tmc2240")
DEFAULT_TICK_RATE = 40000
MAX_SEGMENT_TIME = 0.1
EXPORT_BATCH = 64
# Largest distance between a piece and the stepper's position, in phase
# units (1/256 of a full step), checked every EXPORT_CHECK_TIME seconds
EXPORT_TOLERANCE = 0.25
EXPORT_CHECK_TIME = 0.0005
CORRECTION_CHUNK = 24

CONFIG_CMD = "config_phase_stepper oid=%c spi_oid=%c swap_coils=%c"
START_CMD = "phase_stepper_start oid=%c pos=%u"
STOP_CMD = "phase_stepper_stop oid=%c"
STOP_RESPONSE = "phase_stepper_stopped oid=%c"
SEGMENT_CMD = (
    "queue_phase_segment oid=%c clock=%u duration=%u inv=%u shift=%c"
    " p0=%u c1=%i c2=%i"
)
CORRECTION_CMD = (
    "phase_stepper_set_correction oid=%c dir=%c offset=%hu data=%*s"
)
FADE_CMD = (
    "phase_stepper_set_fade oid=%c dir=%c harmonic=%c mag=%hu phase=%hu"
    " full=%u zero=%u slope=%u"
)


class PhaseStepper:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.stepper_name = config.get_name().split(None, 1)[1]
        self.tick_rate = config.getint(
            "tick_rate", DEFAULT_TICK_RATE, minval=1000
        )
        self.swap_coils = config.getboolean("swap_coils", True)
        self.correction = self._read_correction(config)
        self.correction_on = True
        # The driver first, so that its SPI bus is configured on the mcu before
        # config_phase_stepper is sent
        tmc = self._load_driver(config)
        tmc_spi = getattr(tmc.mcu_tmc, "tmc_spi", None)
        if (
            tmc_spi is None
            or tmc_spi.spi.is_software()
            or tmc_spi.chain_len > 1
        ):
            raise config.error(
                "phase_stepping %s: the driver must use hardware SPI, not in a"
                " daisy chain" % (self.stepper_name,)
            )
        self.spi = tmc_spi.spi
        self.mcu = self.spi.get_mcu()
        self.oid = self.mcu.create_oid()
        motion_queuing = printer.load_object(config, "motion_queuing")
        self.syncemitter = motion_queuing.allocate_syncemitter(
            self.mcu, config.get_name(), alloc_stepcompress=False
        )
        ffi_main, ffi_lib = chelper.get_ffi()
        self.syncemitter_queue_msg = ffi_lib.syncemitter_queue_msg
        self.ffi_lib = ffi_lib
        self.phase_export_motion = ffi_lib.phase_export_motion
        self.export_segs = ffi_main.new(
            "struct phase_export_seg[]", EXPORT_BATCH
        )
        self.export_params = ffi_main.new("struct phase_export_params *")
        self.export_next_time = ffi_main.new("double *")
        self.motion_queuing = motion_queuing
        self.tmc = tmc
        self.mode = "step_dir"
        # The operation the stepper is out of phase mode for: None,
        # "home_rails", "homing_move" or "force_move"
        self.hold = None
        self.enter_requested = False
        self.is_shutdown = False
        self.reactor = printer.get_reactor()
        self.stop_cmd = self.stop_query_cmd = None
        self.start_cmd = None
        self.correction_cmd = self.fade_cmd = None
        self.segment_tag = None
        self.toolhead = self.stepper = self.enable_line = None
        # Phase mode state
        self.origin = 0.0
        self.export_time = 0.0
        self.last_end_time = self.last_end_clock = None
        self.mcu.register_config_callback(self._build_config)
        motion_queuing.register_flush_callback(self._flush)
        printer.register_event_handler("klippy:connect", self._handle_connect)
        printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        # Register commands
        gcode = printer.lookup_object("gcode")
        name = self.stepper_name
        if not printer.lookup_objects("phase_stepping"):
            # The first section also answers for all
            gcode.register_mux_command(
                "SET_PHASE_STEPPING",
                "STEPPER",
                None,
                self.cmd_SET_PHASE_STEPPING_ALL,
                desc=self.cmd_SET_PHASE_STEPPING_help,
            )
        gcode.register_mux_command(
            "SET_PHASE_STEPPING",
            "STEPPER",
            name,
            self.cmd_SET_PHASE_STEPPING,
            desc=self.cmd_SET_PHASE_STEPPING_help,
        )

    def _load_driver(self, config):
        for name in DRIVER_SECTIONS:
            section = "%s %s" % (name, self.stepper_name)
            if not config.has_section(section):
                continue
            driver = config.getsection(section)
            if driver.get("hold_current", None, note_valid=False):
                raise config.error(
                    "Option 'hold_current' in section '%s' can not be used"
                    " with phase stepping" % (section,)
                )
            return self.printer.load_object(config, section)
        raise config.error(
            "phase_stepping %s: no tmc5160 or tmc2240 section for this"
            " stepper" % (self.stepper_name,)
        )

    def _build_config(self):
        error = self.printer.config_error
        kin = self.printer.lookup_object("toolhead").get_kinematics()
        if not isinstance(kin, (CartKinematics, CoreXYKinematics)):
            raise error(
                "phase_stepping: only cartesian and corexy kinematics are"
                " supported"
            )
        if self.mcu.try_lookup_command(CONFIG_CMD) is None:
            raise error(
                "The firmware of mcu '%s' lacks phase stepping. Enable 'Support"
                " TMC phase stepping' in make menuconfig."
                % (self.mcu.get_name(),)
            )
        # Its steppers take turns at this rate
        peers = self._mcu_peers()
        if any(peer.tick_rate != self.tick_rate for peer in peers):
            raise error(
                "phase_stepping: tick_rate must be the same for all steppers"
                " on mcu '%s'" % (self.mcu.get_name(),)
            )
        if peers[0] is self:
            self.mcu.add_config_cmd(
                "phase_stepping_set_rate rate=%d" % (self.tick_rate,)
            )
        self.mcu.add_config_cmd(
            "config_phase_stepper oid=%d spi_oid=%d swap_coils=%d"
            % (self.oid, self.spi.get_oid(), self.swap_coils)
        )
        # An mcu that is still configured can also still be in phase mode,
        # when Kalico ended without leaving it
        self.mcu.add_config_cmd(
            STOP_CMD.replace("%c", "%d") % (self.oid,), on_restart=True
        )
        # Start and stop go out in order with the driver's register writes
        cq = self.spi.get_command_queue()
        self.stop_cmd = self.mcu.lookup_command(STOP_CMD, cq=cq)
        self.stop_query_cmd = self.mcu.lookup_query_command(
            STOP_CMD, STOP_RESPONSE, oid=self.oid, cq=cq
        )
        self.start_cmd = self.mcu.lookup_command(START_CMD, cq=cq)
        self.correction_cmd = self.mcu.lookup_command(CORRECTION_CMD)
        self.fade_cmd = self.mcu.lookup_command(FADE_CMD)
        self.segment_tag = self.mcu.lookup_command(
            SEGMENT_CMD
        ).get_command_tag()

    def _handle_connect(self):
        printer = self.printer
        self.toolhead = printer.lookup_object("toolhead")
        force_move = printer.lookup_object("force_move")
        self.stepper = force_move.lookup_stepper(self.stepper_name)
        stepper_enable = printer.lookup_object("stepper_enable")
        self.enable_line = stepper_enable.lookup_enable(self.stepper_name)
        self.enable_line.register_state_callback(self._handle_stepper_enable)
        self.set_correction(self.correction)
        self._register_homing_leave_first()
        # After the handlers registered while the config was read
        printer.register_event_handler(
            "homing:homing_move_end", self._handle_homing_move_end
        )
        printer.register_event_handler(
            "homing:home_rails_end", self._handle_home_rails_end
        )
        printer.register_event_handler(
            "force_move:manual_move_begin", self._handle_manual_move_begin
        )
        # Leaving waits for the motion to end. Handlers registered while the
        # config was read come first, because those of fans switch off at the
        # print time of the event, which would be in the past after the wait.
        printer.register_event_handler(
            "gcode:request_restart", self._handle_request_restart
        )

    def _mcu_peers(self):
        return [
            peer
            for name, peer in self.printer.lookup_objects("phase_stepping")
            if peer.mcu is self.mcu
        ]

    def _register_homing_leave_first(self):
        # The stepper must be out of phase mode before any other handler
        # changes driver, heater or probe state. The printer has no API to
        # order handlers. G28 sends home_rails_begin before it sets the
        # position and the homing current; probing sends only
        # homing_move_begin.
        for event, handler in (
            ("homing:home_rails_begin", self._handle_home_rails_begin),
            ("homing:homing_move_begin", self._handle_homing_move_begin),
        ):
            handlers = self.printer.event_handlers.setdefault(event, [])
            if handler not in handlers:
                handlers.insert(0, handler)

    def _involved_in(self, steppers):
        return any(s.get_name() == self.stepper_name for s in steppers)

    def _handle_home_rails_begin(self, homing_state, rails):
        # On CoreXY an endstop also carries the other axis's motor
        steppers = [s for rail in rails for s in rail.get_steppers()]
        steppers += [
            s
            for rail in rails
            for es, name in rail.get_endstops()
            for s in es.get_steppers()
        ]
        if self._involved_in(steppers):
            self._hold_and_leave("home_rails")

    def _handle_homing_move_begin(self, hmove):
        if self.hold == "home_rails":
            return
        steppers = [
            stepper
            for mcu_endstop in hmove.get_mcu_endstops()
            for stepper in mcu_endstop.get_steppers()
        ]
        if self._involved_in(steppers):
            self._hold_and_leave("homing_move")

    def _release_hold_and_enter(self):
        self.hold = None
        try:
            self._auto_enter()
        except Exception:
            # The request made by the leave would try again after the
            # command and shut the printer down
            self.enter_requested = False
            raise

    def _handle_homing_move_end(self, hmove):
        if self.hold == "homing_move":
            self._release_hold_and_enter()

    def _handle_home_rails_end(self, homing_state, rails):
        if self.hold != "home_rails":
            return
        try:
            self._release_hold_and_enter()
        except Exception:
            if homing_state.homing_successful:
                raise
            logging.exception(
                "phase_stepping %s: error entering phase mode after"
                " failed homing",
                self.stepper_name,
            )

    def _handle_manual_move_begin(self, stepper):
        # The enter runs after the G-code command; STEPPER_BUZZ moves
        # many times in one command
        if stepper is self.stepper and self.hold is None:
            self._hold_and_leave("force_move")

    def _set_tmc_field(self, field_name, value):
        fields = self.tmc.fields
        reg_val = fields.set_field(field_name, value)
        self.tmc.mcu_tmc.set_register(
            fields.lookup_register(field_name), reg_val
        )

    def _read_mscnt(self):
        fields = self.tmc.fields
        reg_val = self.tmc.mcu_tmc.get_register("MSCNT")
        return fields.get_field("mscnt", reg_val)

    def _units_per_mm(self):
        # MSCNT falls as the position rises on a stepper that is not inverted
        stepper = self.stepper
        microsteps = 256 >> self.tmc.fields.get_field("mres")
        units = 256.0 / (stepper.get_step_dist() * microsteps)
        return units if stepper.get_dir_inverted()[0] else -units

    def _to_phase(self, pos_mm):
        offset = self.stepper.get_mcu_position_offset()
        return (pos_mm + offset) * self._units_per_mm() + self.origin

    def _mcu_phase(self):
        """The phase, in phase units, after the steps made so far."""
        stepper = self.stepper
        pos_mm = stepper.get_mcu_position() * stepper.get_step_dist()
        return pos_mm * self._units_per_mm() + self.origin

    def phase_at(self, position):
        """The phase, in phase units, that belongs to a toolhead position."""
        return self._to_phase(self.stepper.calc_position_from_coord(position))

    def get_cycle_length(self):
        """Way of the stepper in mm for one electrical cycle."""
        return PHASE_UNITS / abs(self._units_per_mm())

    def _wait_for_rest(self):
        # With a shaper the stepper moves on after the last planned move
        sk = self.stepper.get_stepper_kinematics()
        tail = self.ffi_lib.itersolve_get_gen_steps_post_active(sk)
        if tail > 0.0:
            self.toolhead.dwell(tail)
        # Moves still in the lookahead queue enable the motor only once
        # their steps are generated
        self.toolhead.wait_moves()
        self.toolhead.flush_step_generation()

    def enter(self):
        if self.mode == "phase":
            return
        self._wait_for_rest()
        if not self.enable_line.is_motor_enabled():
            raise self.printer.command_error(
                "Stepper %s is not enabled" % (self.stepper_name,)
            )
        stepper = self.stepper
        self.origin = 0.0
        self.origin = (self._read_mscnt() - self._mcu_phase()) % PHASE_UNITS
        try:
            self.tmc.current_helper.set_direct_mode(True)
            phase = self._to_phase(stepper.get_commanded_position())
            pos_q8 = int(round(phase * Q8)) & 0xFFFFFFFF
            self.start_cmd.send([self.oid, pos_q8])
            self._set_tmc_field("direct_mode", 1)
        except Exception:
            self._undo(self._send_stop)
            raise
        # The next move starts at the last move time at the earliest and its
        # shaper lead-in reaches back by up to the kin flush delay, which the
        # toolhead keeps clear of the step generation time
        self.export_time = (
            self.toolhead.get_last_move_time()
            - self.motion_queuing.get_kin_flush_delay()
        )
        self.last_end_time = self.last_end_clock = None
        self.mode = "phase"

    def _undo(self, first):
        """Give the driver back to normal stepping, as far as possible: a
        write can reach it although its reply fails. Returns the first
        error."""
        error = None
        for step in (
            first,
            lambda: self._set_tmc_field("direct_mode", 0),
            lambda: self.tmc.current_helper.set_direct_mode(False),
        ):
            try:
                step()
            except Exception as e:
                logging.exception(
                    "phase_stepping %s: error leaving phase mode",
                    self.stepper_name,
                )
                error = error or e
        return error

    def _send_stop(self):
        if self.mcu.is_fileoutput():
            # No mcu to answer
            self.stop_cmd.send([self.oid])
        else:
            self.stop_query_cmd.send([self.oid])

    def leave(self):
        if self.mode != "phase":
            return
        self._wait_for_rest()
        self._send_stop()
        self.mode = "step_dir"
        error = self._undo(self._check_position)
        if error is not None:
            raise error

    def _wanted(self):
        return (
            not self.is_shutdown
            and self.hold is None
            and self.enable_line.is_motor_enabled()
        )

    def _auto_enter(self):
        if self._wanted():
            self.enter()

    def _after_command(self, action, callback):
        # Runs once the G-code command that asked has finished and
        # released the mutex. Nobody else would hear of an error.
        def run(eventtime):
            try:
                with self.printer.lookup_object("gcode").get_mutex():
                    callback()
            except Exception as e:
                message = "Error %s phase mode on stepper %s: %s" % (
                    action,
                    self.stepper_name,
                    e,
                )
                logging.exception("phase_stepping: %s", message)
                self.printer.invoke_shutdown(message)

        self.reactor.register_callback(run)

    def _request_enter(self):
        self.enter_requested = True

        def enter():
            # Stays set: a leave can come between two requests
            if self.enter_requested:
                self.hold = None
                self._auto_enter()

        self._after_command("entering", enter)

    def _hold_and_leave(self, hold):
        self.hold = hold
        self._request_enter()
        self.leave()

    def _check_position(self):
        if self.mcu.is_fileoutput():
            return
        mscnt, expected = self._read_mscnt(), self._mcu_phase()
        diff = (mscnt - expected + PHASE_UNITS / 2) % PHASE_UNITS
        microstep = self.stepper.get_step_dist() * abs(self._units_per_mm())
        if abs(diff - PHASE_UNITS / 2) > microstep / 2:
            logging.warning(
                "Stepper %s lost its position while phase stepping:"
                " MSCNT %d, expected %d",
                self.stepper_name,
                mscnt,
                int(round(expected)) % PHASE_UNITS,
            )

    def _handle_stepper_enable(self, print_time, is_enable):
        if is_enable:
            self._request_enter()
        else:
            self._after_command("leaving", self.leave)

    def _handle_request_restart(self, print_time):
        # The mcu keeps its loop running across a host restart, and a
        # scheduled leave would wait on the G-code mutex RESTART holds
        try:
            self.leave()
        except Exception:
            logging.exception(
                "phase_stepping %s: error leaving phase mode on restart",
                self.stepper_name,
            )

    def _handle_shutdown(self):
        # The mcu accepts no bus traffic after a shutdown, so this only
        # resets host state: the mode and the cached driver fields. A
        # restart rebuilds the TMC objects from the config.
        self.is_shutdown = True
        if self.mode != "phase":
            return
        fields = self.tmc.fields
        fields.set_field("direct_mode", 0)
        self.tmc.current_helper.clear_direct_mode_cached()
        self.mode = "step_dir"

    def _flush(self, flush_time, step_gen_time):
        if self.mode != "phase":
            return
        stepper = self.stepper
        sk = stepper.get_stepper_kinematics()
        offset, units = stepper.get_mcu_position_offset(), self._units_per_mm()
        mcu_freq = float(self.mcu.seconds_to_clock(1.0))
        # The running steppers of the mcu take turns at tick_rate frames
        # per second in total
        running = sum(peer.mode == "phase" for peer in self._mcu_peers())
        params = self.export_params
        params.max_duration = min(
            MAX_SEGMENT_TIME, MAX_SEGMENT_TICKS / mcu_freq
        )
        params.min_duration = running / self.tick_rate
        params.tolerance = EXPORT_TOLERANCE / abs(units)
        params.check_interval = EXPORT_CHECK_TIME
        half_tick = 0.5 / mcu_freq
        segs = self.export_segs
        next_time = self.export_next_time
        start_time = self.export_time
        while True:
            count = self.phase_export_motion(
                sk,
                start_time,
                step_gen_time,
                params,
                segs,
                EXPORT_BATCH,
                next_time,
            )
            for i in range(count):
                self._queue_segment(segs[i], half_tick, offset, units)
            start_time = next_time[0]
            if count < EXPORT_BATCH:
                break
        self.export_time = start_time

    def _queue_segment(self, seg, half_tick, offset, units):
        mcu = self.mcu
        end_time = seg.print_time + seg.duration
        clock = mcu.print_time_to_clock(seg.print_time)
        end_clock = mcu.print_time_to_clock(end_time)
        # Continuity is decided on print times: the print time to clock
        # conversion of a secondary mcu can change between flushes
        last_end_clock = self.last_end_clock
        continues = (
            last_end_clock is not None
            and abs(seg.print_time - self.last_end_time) <= half_tick
        )
        if continues:
            clock = last_end_clock
        duration = end_clock - clock
        if duration < 1:
            if continues:
                # The next segment continues from the end of this one
                self.last_end_time = end_time
            return
        *fields, c1, c2 = encode_segment(
            clock,
            duration,
            (seg.p0 + offset) * units + self.origin,
            seg.c1 * units,
            seg.c2 * units,
        )
        if not c1 and not c2 and not continues:
            # A stationary segment after a gap adds nothing: the mcu holds
            # the last position. Queuing it could put its start in the past
            # (the trapq fills an idle period with a null move).
            return
        data = (self.segment_tag, self.oid, *fields)
        data += (c1 & 0xFFFFFFFF, c2 & 0xFFFFFFFF)
        self.syncemitter_queue_msg(self.syncemitter, clock, data, len(data))
        self.last_end_time = end_time
        self.last_end_clock = end_clock

    def get_status(self, eventtime):
        return {
            "mode": self.mode,
            "correction": self._correction_status(),
        }

    cmd_SET_PHASE_STEPPING_help = "Switch the phase stepping correction"

    def cmd_SET_PHASE_STEPPING(self, gcmd):
        self._switch_correction(gcmd, [self])

    def cmd_SET_PHASE_STEPPING_ALL(self, gcmd):
        peers = self.printer.lookup_objects("phase_stepping")
        self._switch_correction(gcmd, [peer for _, peer in peers])

    def _switch_correction(self, gcmd, peers):
        on = bool(gcmd.get_int("CORRECTION", minval=0, maxval=1))
        peers = [p for p in peers if p.correction is not None or not on]
        if not peers:
            raise gcmd.error("There is no correction to apply")
        self.toolhead.wait_moves()
        for peer in peers:
            peer.set_correction(peer.correction, on)

    def _read_correction(self, config):
        terms = []
        for option in ("correction_rising", "correction_falling"):
            values = config.getlists(option, (), seps=(":", ","), parser=float)
            try:
                terms.append(parse_terms(values))
            except ValueError as e:
                raise config.error(
                    "Invalid %s in section '%s': %s"
                    % (option, config.get_name(), e)
                )
        return Correction(*terms) if any(terms) else None

    def _correction_status(self):
        if self.correction is None:
            return "none"
        return "on" if self.correction_on else "off"

    def set_correction(self, correction, on=True):
        """Apply a Correction, or None for none, with the speeds of its fades
        in mm/s of the stepper. The stepper has to stand still."""
        self.correction, self.correction_on = correction, on
        # Zeros are sent too: the mcu can hold an earlier correction
        active = correction if correction and on else ([], [])
        for falling, terms in enumerate(active):
            self._send_terms(falling, terms)

    def get_correction_state(self):
        return self.correction, self.correction_on

    def save_correction(self, configfile):
        section = "phase_stepping %s" % (self.stepper_name,)
        rising, falling = self.correction or ([], [])
        configfile.set(section, "correction_rising", format_terms(rising))
        configfile.set(section, "correction_falling", format_terms(falling))

    def _send_terms(self, falling, terms):
        # The table holds what applies at every speed
        table = build_correction_table([t[:3] for t in terms if not t.fade])
        for offset in range(0, PHASE_UNITS, CORRECTION_CHUNK):
            chunk = table[offset : offset + CORRECTION_CHUNK]
            data = b"".join(v.to_bytes(2, "little", signed=True) for v in chunk)
            self.correction_cmd.send([self.oid, falling, offset, data])
        fade = (0,) * 6
        # At most one term fades
        for t in terms:
            if t.fade:
                units_per_mm = abs(self._units_per_mm())
                fade = encode_fade(
                    t.h,
                    t.size,
                    t.angle,
                    t.fade[0] * units_per_mm,
                    t.fade[1] * units_per_mm,
                    self.mcu.seconds_to_clock(1.0),
                )
        self.fade_cmd.send([self.oid, falling, *fade])


def load_config_prefix(config):
    config.get_printer().load_object(config, "phase_stepping_calibrate")
    return PhaseStepper(config)
