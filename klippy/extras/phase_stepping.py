# TMC5160 and TMC2240 phase stepping: host module
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from klippy.kinematics.cartesian import CartKinematics
from klippy.kinematics.corexy import CoreXYKinematics

DRIVER_SECTIONS = ("tmc5160", "tmc2240")
DEFAULT_TICK_RATE = 40000

CONFIG_CMD = "config_phase_stepper oid=%c spi_oid=%c swap_coils=%c"


class PhaseStepper:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.stepper_name = config.get_name().split(None, 1)[1]
        self.tick_rate = config.getint(
            "tick_rate", DEFAULT_TICK_RATE, minval=1000
        )
        self.swap_coils = config.getboolean("swap_coils", True)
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
        self.mcu.register_config_callback(self._build_config)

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

    def _mcu_peers(self):
        return [
            peer
            for name, peer in self.printer.lookup_objects("phase_stepping")
            if peer.mcu is self.mcu
        ]

    def get_status(self, eventtime):
        return {
            "mode": "step_dir",
        }


def load_config_prefix(config):
    return PhaseStepper(config)
