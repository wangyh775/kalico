# Snapmaker U1 source port for Kalico (experimental)

This PR directly incorporates public GPLv3 source from Snapmaker/u1-klipper,
rather than substituting independent implementations. Original code is
retained wherever compatible. Each port identifies its upstream blob and
original source path in the file header. Original copyright notices are
retained where present.

## Source and adaptation boundaries

| U1 source | Kalico destination | Port scope |
| --- | --- | --- |
| [machine_state_manager.py](https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/machine_state_manager.py) | extras/machine_state_manager.py | Original enums, transition tables, hooks, history, commands; native print events and shutdown guard |
| [exception_manager.py](https://github.com/Snapmaker/u1-klipper/blob/main/klippy/exception_manager.py) | extras/exception_manager.py | Original numeric codes, parsing, queue, deduplication, query and clear; RAM-only; optional vendor RPC |
| [print_task_config.py](https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/print_task_config.py) | extras/print_task_config.py | Original preference dictionary and SET_PRINT_PREFERENCES logic; single extruder, RAM-only |
| [homing.py](https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/homing.py) | extras/homing.py, extras/homing_repeatability.py | Original trigger-span expression and pre-touch delay; Kalico homing path retained |
| [flow_calibrator.py](https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/flow_calibrator.py) | extras/pressure_advance_advisor.py | Original next-K, two-point zero crossing, regression and separate accel/decel fit; measurement wrapper only |
| [filament_entangle_detect.py](https://github.com/Snapmaker/u1-klipper/blob/main/klippy/extras/filament_entangle_detect.py) | extras/filament_entangle_detect.py | Original count threshold, skip window, sensitivity and dual-wheel decision; Kalico GPIO edge-counter backend |

No MCU protocol change is required for these adaptations on firmware
that already supports GPIO counters. No U1 board config or vendor binary
is included. PR #15 owns recovery; it is unchanged.

## Original state manager

```ini
[machine_state_manager]
history_size: 64
```

```gcode
GET_MACHINE_STATE
SET_MAIN_STATE MAIN_STATE=BED_LEVELING ACTION=BED_LEVELING
GET_STATE_HISTORY SHOW_ERROR=1
EXIT_TO_IDLE REQ_FROM_STATE=BED_LEVELING
SHOW_STATE_RULES
```

State names and numeric enums follow the original U1 implementation.
The native Klippy readiness/shutdown remains authoritative. Shutdown
forces ABNORMAL without running user hooks. Native print lifecycle is
observed automatically; custom stages need explicit macro calls.
Moonraker can subscribe to machine_state_manager. This manager does not
authorize movement, bypass native interlocks, or start a print.

## Original exception manager

```ini
[exception_manager]
vendor_remote_notifications: False
```

```gcode
RAISE_EXCEPTION ID=523 INDEX=0 CODE=38 ONESHOT=0 LEVEL=2 MSG="Supply anomaly"
QUERY_EXCEPTION
CLEAR_EXCEPTION ID=523 INDEX=0 CODE=38
```

U1 numeric codes and asynchronous notification queue are retained.
One-shot reports are exposed as last_exception; non-one-shot reports
remain in exceptions until cleared. Subscribe to exception_manager
via Moonraker. U1's persistence and async-file services are not ported,
so IS_PERSISTENT=1 is explicitly rejected. Stock Moonraker does not
provide U1's raise_exception and clear_exception remote methods;
leave vendor_remote_notifications disabled unless a compatible receiver
has been installed. Exception levels are metadata, not automatic
pause/cancel actions. Native shutdown protection is not modified.

## Original task preferences (single tool)

```ini
[print_task_config]
auto_bed_leveling: True
flow_calibrate: False
shaper_calibrate: False
time_lapse_camera: False
filament_entangle_detect: False
```

```gcode
SET_PRINT_PREFERENCES BED_LEVEL=1 FLOW_CALIBRATE=0
GET_PRINT_TASK_CONFIG
RESET_PRINT_TASK_CONFIG
```

The original U1 preference names and dictionary are used. Preferences
are RAM-only, locked during printing/paused. Vendor RFID, feeder,
four-tool mapping and disk config APIs were removed from the executable
subset. Other flags are metadata unless a compatible macro or module
consumes them. Example macro fragment:

```jinja
{% if printer.print_task_config.auto_bed_leveling %}
  BED_MESH_CALIBRATE
{% endif %}
```

Do not use preferences to bypass mandatory machine safety checks.

## Repeated endstop homing

```ini
[homing_repeatability]
axes: xy
samples: 3
tolerance: 0.02
retries: 0
second_homing_before_delay: 0.1
```

The U1 trigger-span expression and settling delay are used in the
existing Kalico homing implementation. Samples are taken at equal
second-homing speed, excluding the first fast approach; every motor is
checked. Supported only on independent Cartesian XY rails with physical
MCU endstops, positive retract distance, no sensorless homing and no
dual carriage. The native error path remains intact. This does not
measure absolute servo accuracy. Cold-machine motion tests are required.

## Original PA numerical methods

```ini
[pressure_advance_advisor]
max_k: 1.0
```

```gcode
PA_ADVISOR_ADD K=0.1 ERROR=-2
PA_ADVISOR_ADD K=0.2 ERROR=-1
PA_ADVISOR_ADD K=0.4 ERROR=1
PA_ADVISOR_RESULT
```

The source-ported U1 numerical functions use NumPy. The wrapper accepts
external measurements and returns a bounded fitted candidate (0.3 for
this synthetic dataset). It refuses extrapolation and does not apply
or save PA. U1's external FIFO calculation service, inductance-coil
acquisition and automatic extrusion sequence remain unported. A
validated sensor backend is required; load-cell force is not melt flow.

## Original dual-wheel entanglement detector

```ini
# Example only. Replace pins and calibrate detection_length before use.
# [filament_entangle_detect feed]
# extruder: extruder
# wheel_pin: <actual encoder pin>
# wheel_2_pin: <actual second encoder pin>
# detection_length: <measured threshold in mm>
# sensitivity: medium
# detect_factor: 1.0
# skip_length: 20
# report_timeout: 0.5
```

Uses existing Kalico MCU_counter in place of U1 feeder wheels. The
upstream threshold algorithm is retained. Fresh reports are required;
reverse motion resets the observation window. Unsigned edge counts
cannot identify direction, so retract oscillation can bias results.
The output is advisory only; no automatic pause is issued. Requires
two real encoder channels. U1 feeder hardware, RFID, material-specific
TPU calibration and factory mode are not ported. Inspect last_fault
or subscribe to exception_manager for the U1 code 523/0/38.

## Validation

```sh
python3 -m pip install numpy
python3 -m unittest discover -s test/u1_machine_control -v
```

The PR is experimental. Unit tests cover source-ported numeric functions,
state transition rules, task preference handling, exception parsing and
dual-wheel thresholds. Hardware, timing and integration have not yet
been validated. Do not enable repeated homing or encoder diagnostics
on production jobs before cold-machine tests.
