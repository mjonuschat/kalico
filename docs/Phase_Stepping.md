# Phase stepping

With phase stepping the micro-controller sets the coil currents of a stepper
itself. Together with a calibration this makes the motors run more smoothly
and quietly. This feature is experimental.

The micro-controller side follows the design of phase stepping in
[Prusa's firmware](https://github.com/prusa3d/Prusa-Firmware-Buddy).

## Setup

You need:

- an STM32H7, or an STM32F405, F407, F427, F429 or F446 micro-controller,
  with "Support TMC phase stepping" enabled in `make menuconfig`
- a TMC5160 or TMC2240 on hardware SPI (`spi_bus`), not in a daisy chain
- cartesian or CoreXY kinematics

Of the STM32F4 chips only the F429 has been tested, on a bench board with
two phase steppers at the default `tick_rate` of 40000.

Add a section for each stepper, for all motors of a belt:

```
[phase_stepping stepper_x]

[phase_stepping stepper_y]
```

For all drivers on the same SPI bus set `spi_speed: 4100000` on an STM32H7
and `spi_speed: 4000000` on an STM32F4. Do not use StealthChop or
`hold_current` on phase-stepped drivers.

If a motor jumps when it is enabled or turns the wrong way, set
`swap_coils: False` in its section.

## Calibration

The calibration measures the vibration of the motors with an accelerometer
and corrects it.

Set up the accelerometer and `[resonance_tester]` as described in
[measuring resonances](Measuring_Resonances.md). Finish the setup of motor
currents and chopper settings first. Then clear the bed, because the head
moves over the middle of it at full speed, and run:

```
G28
PHASE_STEPPING_CALIBRATE
SAVE_CONFIG
```

This takes about 20 minutes.

For each belt the console shows what happened to each harmonic (H1, H2 and H4)
while the motor turns either way (rising and falling): it is on, fades out above
a speed, or is left out, with the reason. Fade speeds are belt speeds, as in
`printer.cfg`. On CoreXY a belt runs up to 1.41 times as fast as the head. The
measurements of each belt are saved to `/tmp/phase_calibration_*.json`. Copy these files if you want to report a
problem, as `/tmp` is emptied at a reboot.

Calibrate again after changing a motor, a driver, its current, its chopper
settings, or parts of the motion system.

To hear or see the difference, switch the correction off and on:

```
SET_PHASE_STEPPING CORRECTION=0
SET_PHASE_STEPPING CORRECTION=1
```

## Troubleshooting

- **"tick rate too high for spi rate":** raise `spi_speed` of the driver or
  lower `tick_rate`.
- **Driver errors on an STM32H7 after raising `spi_speed` of a TMC5160:** use
  4000000, with `tick_rate: 30000`.
