# Test the phase stepping calibration
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
import pathlib
import re

import pytest

pytest.importorskip("numpy")
import phase_run  # noqa: E402
from phase_printer_sim import known_errors, to_complex  # noqa: E402

HERE = pathlib.Path(__file__).parent
SETUP = """
import sys
sys.path.insert(0, %r)
import phase_printer_sim
phase_printer_sim.install(**%r)
# The order of the messages does not matter here
SerialReader.raw_send = raw_send
"""
# Kalico looks only ten times per second whether a calculation is done
WITHOUT_PROCESS = """
from klippy.extras.shaper_calibrate import ShaperCalibrate
ShaperCalibrate.background_process_exec = lambda self, f, args: f(*args)
"""
TESTER = """
[adxl345]

[resonance_tester]
accel_chip: adxl345
probe_points: 1,1,20
"""
CARTESIAN = (HERE / "klippy" / "phase_stepping.cfg").read_text()
SMALL = CARTESIAN.replace("position_max: 250", "position_max: 120") + TESTER
PHASE_Y = re.search(r"\[phase_stepping stepper_y\]\n(.+\n)+", SMALL).group()
ONE_BELT = SMALL.replace(PHASE_Y, "")
SECOND_MOTOR = """
[stepper_x1]
step_pin: PG0
dir_pin: !PG1
enable_pin: !PG2
microsteps: 16
rotation_distance: 40

[tmc5160 stepper_x1]
cs_pin: PC6
spi_bus: spi1
run_current: .8
sense_resistor: 0.075
"""
PHASE_X1 = "\n[phase_stepping stepper_x1]\ntick_rate: 50000\n"
COREXY_PAIR = (
    ONE_BELT.replace("kinematics: cartesian", "kinematics: corexy").replace(
        "max_velocity: 300", "max_velocity: 80"
    )
) + (SECOND_MOTOR + PHASE_X1)
CALIBRATE = "G28\nPHASE_STEPPING_CALIBRATE\n"


def launch(config, gcode, dictionary, folder, setup=WITHOUT_PROCESS, **errors):
    setup = SETUP % (str(HERE), errors) + setup
    return phase_run.launch(config, gcode, dictionary, folder, setup)


@pytest.mark.parametrize(
    "config,motors,top_speed",
    [(ONE_BELT, 1, 300), (COREXY_PAIR, 2, 80)],
    ids=["one-motor", "corexy-pair"],
)
def test_calibration(config, motors, top_speed, phase_dictionary, tmp_path):
    succeeded, log = launch(
        config,
        CALIBRATE + "SAVE_CONFIG",
        phase_dictionary,
        tmp_path,
        setup="" if motors == 1 else WITHOUT_PROCESS,
    )
    assert succeeded
    ((before, after),) = re.findall(r"^X belt: (\S+) -> (\S+) um", log, re.M)
    assert float(after) < 0.2 * float(before)
    # The progress shows the speed of the toolhead
    speeds = re.findall(r"^X belt \(1/1\): measuring at (\d+) mm/s", log, re.M)
    assert len(speeds) > 5 and max(map(int, speeds)) <= top_speed
    saved = configparser.ConfigParser()
    text = (tmp_path / "printer.cfg").read_text().split("SAVE_CONFIG")[-1]
    saved.read_string(
        re.sub("^#\\*# ?", "", text.split("\n", 3)[-1], flags=re.M)
    )
    names = ["stepper_x", "stepper_x1"][:motors]
    assert saved.sections() == ["phase_stepping " + name for name in names]
    for number, name in enumerate(names):
        for falling, option in enumerate(
            ("correction_rising", "correction_falling")
        ):
            errors = known_errors(number, falling)
            values = saved["phase_stepping " + name][option].split(",")
            terms = [list(map(float, value.split(":"))) for value in values]
            assert [h for h, *_ in terms] == [1, 2, 4]
            for h, size, angle, *_ in terms:
                left = to_complex(size, angle) + errors[h]
                assert abs(left) < 0.15 * abs(errors[h])
