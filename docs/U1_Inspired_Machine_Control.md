# U1-inspired optional machine control modules (experimental)

Independent GPLv3 implementation inspired by Snapmaker U1. References:
- https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/machine_state_manager.py
- https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/print_task_config.py
- https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/homing.py
- https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/flow_calibrator.py
- https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/filament_feed.py

No U1 firmware protocol, proprietary calculation service, or vendor-specific
board configuration is required. No automatic shutdown recovery is added here;
PR #15 owns the recovery engine. All modules are opt-in, no MCU rebuild.
Hardware behavior is not yet validated.

## Machine state and faults

```ini
[machine_state_manager]
history_size: 64
```

Subscribe to the Klipper object machine_state_manager via Moonraker.
state is the authoritative native Klippy state; job_state is SD task state;
phase is a separate advisory stage. A phase never changes printer readiness.
Homing phase is observed automatically; other phases are explicit macro labels.
History is RAM-only, bounded, and session + sequence identify each event.
Native shutdown and connect-error events and print errors produce codes.
A code is not recovery permission. The fault observer does not replace safety
handlers or PAUSE.

```gcode
GET_MACHINE_STATE
SET_MACHINE_PHASE PHASE=preheating
REPORT_MACHINE_FAULT CODE=EXTRUSION_CLOG SOURCE=filament_force SEVERITY=warning MESSAGE="Inspect extrusion"
```

## Print preferences

```ini
[print_task_config]
auto_bed_mesh: True
auto_z_calibration: True
auto_pressure_advance: False
auto_shaper_calibration: False
first_layer_z_adjust: False
filament_force_detect: False
print_recovery: False
wait_bed: True
wait_chamber: True
thermal_compensation: False
```

SET_PRINT_PREFERENCES WAIT_CHAMBER=0 AUTO_BED_MESH=1 before starting the
SD job. GET_PRINT_TASK_CONFIG shows pending, active and defaults.
RESET_PRINT_PREFERENCES resets pending preferences. The first SD start
locks the active snapshot until terminal/reset events, including across
normal pause/resume. These are flags, not automatic actions; existing
PRINT_START and other macros must explicitly read them and implement
the machine-specific behavior. They cannot disable native heater protection.
Example macro fragment for a normal SD job:

```jinja
{% set opts = printer.print_task_config.active %}
{% if opts and opts.wait_bed %}
  M190 S{params.BED|default(120)|float}
{% endif %}
```

Ensure other mandatory safety/temperature checks remain in PRINT_START.

## XY homing repeatability

```ini
[homing_repeatability]
axes: xy
samples: 3
tolerance: 0.02
retries: 0
```

Requires Cartesian independent XY rails with physical MCU endstops,
positive existing homing_retract_dist, and no dual carriage or sensorless
homing. Z is explicitly unsupported. Uses the normal second home speed
for all samples; compares max-min trigger pulse counts times step distance
for each motor. The normal homing error path rejects failures.
GET_HOMING_REPEATABILITY reports the last result.
This measures trigger repeatability, not servo feedback or absolute accuracy.
Verify retract clearance, endstop behavior and safe speeds on a cold machine
before enabling. Do not use while a part obstructs motion.

## Advisory pressure advance estimator

```ini
[pressure_advance_advisor]
max_k: 1.0
```

PA_ADVISOR_ADD K=0.1 ERROR=-2
PA_ADVISOR_ADD K=0.2 ERROR=-1
PA_ADVISOR_ADD K=0.4 ERROR=1
PA_ADVISOR_RESULT
PA_ADVISOR_RESET

The example yields K=0.3 in a purely synthetic monotonic response.
At least three measured points and a measured zero crossing are required.
No extrapolation, extrusion, heating, automatic application or saving.
A physical measurement backend and validated definition of signed error
are required for actual use. U1's frequency sensor and external calculation
service are not ported; load-cell response is not equivalent to melt flow.

## Advisory supply diagnostics

```ini
[filament_supply_diagnostics]
motion_sensor: encoder
presence_sensor: inlet
```

Requires existing [filament_motion_sensor encoder]; optional
[filament_switch_sensor inlet]. The observer uses native runout events
and reports whether the presence sensor also indicates absence.
GET_FILAMENT_SUPPLY_DIAGNOSTICS shows the last advisory. A missing-motion
event cannot distinguish tangles, clogging or slip. Existing runout
actions remain unchanged. No filament_force integration is assumed.

## Validation

python3 -m unittest discover -s test/u1_machine_control -v

Unit coverage does not establish hardware correctness. Future work:
actual load-cell data acquisition and calibration validation, filament
force adapter, Mainsail controls, U1 G-code state reconstruction in
the separate print recovery PR, and hardware-in-the-loop tests.
