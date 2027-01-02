# Test the phase stepping calibration
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
import json
import pathlib
import re
from types import SimpleNamespace

import pytest

pytest.importorskip("numpy")
import numpy as np  # noqa: E402
import phase_run  # noqa: E402
from phase_printer_sim import known_errors, to_complex  # noqa: E402

from klippy.extras import phase_calibrate_math as calc  # noqa: E402
from klippy.extras import phase_stepping_calibrate as cal  # noqa: E402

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


def test_a_failure_brings_the_old_corrections_back(phase_dictionary, tmp_path):
    config = SMALL.replace(
        "[phase_stepping stepper_y]\n",
        "[phase_stepping stepper_y]\ncorrection_falling: 2:0.02:1.0:20:50\n",
    )
    succeeded, log = launch(
        config, CALIBRATE, phase_dictionary, tmp_path, fails_on="stepper_y"
    )
    assert not succeeded and "The accelerometer failed" in log
    motors = phase_run.motors_after(phase_dictionary, tmp_path)
    x = motors["stepper_x"].corrections
    y = motors["stepper_y"].corrections
    # The first belt was finished and had a table of its own, the second had
    # lost its correction to be measured
    assert re.search(r"^X belt: .* less\)", log, re.M)
    table = [part for part in x[-2] if isinstance(part, bytes)]
    assert x[-2] != x[0] and any(map(any, table))
    assert y[-2] != y[0]
    assert x[-1] == x[0] and y[-1] == y[0]


@pytest.mark.parametrize(
    "config,gcode,reason",
    [
        (SMALL, "PHASE_STEPPING_CALIBRATE", "Must home"),
        (
            SMALL,
            CALIBRATE.replace(
                "\n",
                "\nFORCE_MOVE STEPPER=stepper_x DISTANCE=1 VELOCITY=5\n",
                1,
            ),
            "stepper_x is not in phase stepping mode",
        ),
        (CARTESIAN, CALIBRATE, "needs .resonance_tester"),
        (SMALL + SECOND_MOTOR, CALIBRATE, "stepper_x1 has none"),
        (
            SMALL
            + SECOND_MOTOR.replace(
                "microsteps: 16", "microsteps: 16\nfull_steps_per_rotation: 400"
            )
            + PHASE_X1,
            CALIBRATE,
            "different full steps",
        ),
        (
            SMALL.replace("position_max: 120", "position_max: 50"),
            CALIBRATE,
            "Not enough room",
        ),
    ],
    ids=["home", "mode", "tester", "motors", "steps", "room"],
)
def test_refusals(config, gcode, reason, phase_dictionary, tmp_path):
    succeeded, log = launch(config, gcode, phase_dictionary, tmp_path)
    assert not succeeded and re.search(reason, log)


def test_each_belt_uses_the_accelerometers_that_feel_it():
    printer = SimpleNamespace(
        lookup_object=lambda name: SimpleNamespace(
            register_command=lambda *args, **kwargs: None
        )
    )
    tool = cal.PhaseSteppingCalibrate(
        SimpleNamespace(get_printer=lambda: printer)
    )
    tester = SimpleNamespace(accel_chips=[("x", "chip x"), ("y", "chip y")])
    for direction, chips in (
        ((1.0, 0.0), ["chip x"]),
        ((0.0, 1.0), ["chip y"]),
        ((0.7, -0.7), ["chip x", "chip y"]),
    ):
        belt = SimpleNamespace(direction=direction)
        assert tool._chips(tester, belt) == chips


def tables(correction):
    """Sizes of the harmonics in both tables that were sent."""
    data = b"".join(part for part in correction if isinstance(part, bytes))
    table = np.frombuffer(data, "<i2").reshape(2, 1024)
    return np.abs(np.fft.rfft(table)) / 512


def test_nothing_to_correct(phase_dictionary, tmp_path):
    succeeded, log = launch(
        ONE_BELT, CALIBRATE, phase_dictionary, tmp_path, scale=0.002
    )
    assert succeeded and "X belt: nothing to correct" in log
    assert "less)" not in log
    motor = phase_run.motors_after(phase_dictionary, tmp_path)["stepper_x"]
    # The saved one is gone, and its fade
    assert tables(motor.corrections[0]).max() > 100
    assert not tables(motor.corrections[-1]).any()
    assert motor.corrections[-1] == motor.corrections[1]


def test_a_harmonic_that_does_not_help_is_taken_back(
    phase_dictionary, tmp_path
):
    reject = """
from klippy.extras import phase_calibrate_math as calc
helps = calc.helps
calc.helps = lambda h, *curves: h != 2 and helps(h, *curves)
"""
    succeeded, log = launch(
        ONE_BELT,
        CALIBRATE,
        phase_dictionary,
        tmp_path,
        setup=WITHOUT_PROCESS + reject,
    )
    assert succeeded
    why = "left out (no gain in the check)"
    assert "X belt H2: rising %s, falling %s" % (why, why) in log
    assert re.search(r"^X belt H1: rising on.*, falling on", log, re.M)
    # Everything needed to judge it again is in a file
    (path,) = re.findall(r"^X belt: measurements saved to (.+)$", log, re.M)
    data = json.loads(pathlib.Path(path).read_text())

    def complexes(values):
        return [complex(*v) for v in values]

    for d in ("1", "-1"):
        points = {
            int(h): [
                calc.Point(
                    speed,
                    np.array(complexes(vibration)),
                    [np.array(complexes(a)) for a in answers],
                    doubt,
                )
                for speed, vibration, answers, doubt in found
            ]
            for h, found in data["points"][d].items()
        }
        assert set(calc.fit(points, data["turns"][d])) == {1, 2, 4}
        curves = [data[run][d]["2"] for run in ("first", "second", "after")]
        assert calc.helps(2, *map(np.array, curves))
        assert data["left_out"][d] == {"2": "no gain in the check"}
        assert set(data["solutions"][d]) == {"1", "4"}
        assert data["rest"][d] and data["fitted"][d]["2"]
    motor = phase_run.motors_after(phase_dictionary, tmp_path)["stepper_x"]
    checked, final = map(tables, motor.corrections[-2:])
    assert (checked[:, 1:3] > 100).all()
    assert (final[:, 1] > 100).all() and (final[:, 2] < 1).all()


def test_fade_speeds_are_reported_as_saved():
    """In mm/s of the belt, which is faster than the head on a corexy."""
    belt = cal.Belt("X", [], (0.7, 0.7), 1.4, 0.8)
    calibration = cal.BeltCalibration(
        None, belt, SimpleNamespace(math=calc), None, None, "1/2"
    )
    solution = calc.Solution([], (52.5, 66.25))
    assert calibration._state(solution, None) == (
        "fades out from 42 to 53 mm/s of belt speed"
    )
