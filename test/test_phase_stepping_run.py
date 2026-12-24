# Test the motion of phase stepping in real Kalico runs
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import pathlib

import phase_run
import pytest

CONFIGS = pathlib.Path(__file__).parent / "klippy"
PLAIN = (CONFIGS / "phase_stepping.cfg").read_text()
SHAPER = (
    PLAIN
    + """
[input_shaper]
shaper_type_x: mzv
shaper_freq_x: 40
shaper_type_y: ei
shaper_freq_y: 50
"""
)
COREXY = PLAIN.replace("kinematics: cartesian", "kinematics: corexy")

HOMING = """
G28
G1 X110 Y120 F6000
G28 X
G1 X30 F6000
G28
G1 X20 Y10 F12000
M84
G28 Y
G1 Y15 F6000
"""

COMMANDS = """
G28
G1 X110 F6000
SET_PHASE_STEPPING CORRECTION=0
G1 X60 Y20
SET_PHASE_STEPPING CORRECTION=1
FORCE_MOVE STEPPER=stepper_x DISTANCE=5 VELOCITY=50 ACCEL=1000
G1 X70
G28
G1 X40 Y10
STEPPER_BUZZ STEPPER=stepper_y
G28
SET_KINEMATIC_POSITION X=20.3
G1 X30.3 Y5
"""

# With a polygon of short moves
SHAPED = """
G28
G1 X120 Y120 F12000
G1 X160
G1 Y160
G1 X120 Y120
G1 X130 Y120
G1 X137 Y123
G1 X141 Y129
G1 X141 Y136
G1 X137 Y142
G1 X130 Y145
G1 X123 Y142
G1 X119 Y136
G1 X119 Y129
G1 X123 Y123
G1 X130 Y120
G1 X120 Y120
SET_INPUT_SHAPER SHAPER_TYPE_X=zv
G1 X150
G1 X120 Y150
SET_INPUT_SHAPER SHAPER_FREQ_X=0 SHAPER_FREQ_Y=0
G1 X100 Y100
"""

REST = """
G28
G1 X50 Y50 F12000
G4 P1000
G1 X60
SET_TMC_CURRENT STEPPER=stepper_x CURRENT=0.7
G4 P1000
G1 X50 Y60
G4 P20000
G1 X60 Y50
"""

# Shows whether the hold current is restored
HOLD = """
SET_TMC_CURRENT STEPPER=stepper_x HOLDCURRENT=0.4
SET_TMC_CURRENT STEPPER=stepper_y HOLDCURRENT=0.4
"""

# name: (config, G-code, way of the motors in phase mode in mm)
SCRIPTS = {
    "homing": (PLAIN, HOMING, {"stepper_x": 160, "stepper_y": 145}),
    "commands": (PLAIN, COMMANDS, {"stepper_x": 210, "stepper_y": 35}),
    "shaper": (SHAPER, SHAPED, {"stepper_x": 344, "stepper_y": 330}),
    "rest": (PLAIN, REST, {"stepper_x": 80, "stepper_y": 70}),
    "corexy": (COREXY, HOMING, {"stepper_x": 305, "stepper_y": 65}),
}


@pytest.mark.parametrize("name", SCRIPTS)
def test_motion(name, phase_dictionary, tmp_path):
    config, gcode, travel = SCRIPTS[name]
    succeeded, _log = phase_run.launch(
        config, HOLD + gcode, phase_dictionary, tmp_path
    )
    assert succeeded
    motors = phase_run.motors_after(phase_dictionary, tmp_path)
    assert motors.keys() == travel.keys()
    for stepper, motor in motors.items():
        phase_run.check(motor)
        # A shaper cuts corners
        assert motor.travel() == pytest.approx(travel[stepper], abs=1.0)
