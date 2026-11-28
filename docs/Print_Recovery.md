# Experimental print recovery (v0.1 development)

Host-only, opt-in prototype; no MCU flashing. Not validated on physical
hardware. Do not deploy on a production printer. Never bypass heater or
motion safety protections.

## Configuration

```ini
[print_recovery]
state_file: ~/printer_data/config/print_recovery.json
checkpoint_interval: 5
motion_history_size: 4096
allow_experimental_resume: False
position_tolerance: 0.02
temperature_tolerance: 5
```

The journal directory must exist. Use a dedicated file. A lock prevents
two host sessions from writing the same journal. Sampling and SHA-256
hashing are asynchronous; a process crash can lose recent samples.
Only an explicit HOLD with a current durable record can authorize the
experimental resume path. Check the status before restarting.

## Commands

- PRINT_RECOVERY_STATUS: report in-memory and durable journal, write
  errors, observed progress, file verification and enable status.
- PRINT_RECOVERY_SAVE: explicit barrier as a standalone line in a test
  SD file. Captures a host checkpoint but does not authorize replay.
- PRINT_RECOVERY_HOLD: external command to stop SD dispatch, drain
  queued motion, and capture a checkpoint. Not PAUSE; does not park,
  retract or maintain heater targets after restart.
- PRINT_RECOVERY_CHECK: asynchronously verify the durable file digest and
  checkpoint line boundary when SD is idle.
- PRINT_RECOVERY_RESUME CONFIRM=1 MACHINE_VERIFIED=1: experimental,
  explicit operator-authorized continuation of a verified HOLD only,
  after restart. No automatic homing, heating, movement, or probing.
- PRINT_RECOVERY_DISCARD: discard a record when SD is inactive.

## Controlled restart test (cold/dry motion only initially)

Enable allow_experimental_resume before the original test job starts.
Use a test file with safe motion and no material deposition. During the
job issue PRINT_RECOVERY_HOLD. Confirm state=held, durable_current=true,
a nonempty SHA-256, and no write_error or hash_error in status. Only then
restart. Do not use normal PAUSE/RESUME macros for this test.

After restart, inspect the machine locally. Use a verified safe method
to establish physical XYZ references and clearances, then manually
restore runtime settings and return to the saved transformed and
untransformed XYZ position. Restore heater targets (if any), wait for
stability, and restore mesh, fan, input shaping, active extruder,
velocity limits, and pressure advance. Verify workpiece and extruder
state and all custom macro variables independently. Do not force
kinematic coordinates to bypass homing.

Run PRINT_RECOVERY_CHECK; inspect STATUS for file_verified=true for the
current durable revision. Only after verifying all physical and custom
states, issue PRINT_RECOVERY_RESUME CONFIRM=1 MACHINE_VERIFIED=1.
The authorization is consumed durably before SD dispatch, including
when a held job is resumed by normal SD commands. Recovery does not
replay PRINT_START. The original file offset is restored; elapsed print
statistics are not yet restored. A failed attempt may require manual
salvage; never blindly replay a consumed checkpoint.

## Unexpected faults

The optional toolhead observer attaches SD provenance when a Move is
queued, before lookahead can flush it. It stores a bounded history of
actual planned segments, including transformed XYZ and nominal E,
start/end times, acceleration, cruise and deceleration durations and
speeds. A single source line can produce several segments (e.g. mesh
splitting). Source metadata is diagnostic, not a guarantee that a
macro, async move, or partially dispatched command is replayable.

On Shutdown, fault_location identifies a retained nominal segment,
its distance fraction, nominal position and remaining distance.
A gap, missing clock or expired history does not yield an invented
position. Each reporting MCU has a separate timestamp and estimate in
mcu_reports; configured_mcus includes MCUs that may not report.
Historical stepcompress pulse counts are recorded only if a retained
compressed run covers the requested clock. These are planned pulses,
not execution acknowledgements or encoder readings. A communication
loss may provide no useful clock. The first fault is retained even if
later MCU reports arrive. Unexpected faults remain diagnostic_only.

PRINT_RECOVERY_CHECK can verify the file digest after an unexpected
fault even without an explicit barrier. It does not authorize recovery.
The journal is retained after SD EOF until the host lookahead is empty
and the estimated print clock has passed the queued motion; this is not
proof of successful material deposition.

Future work: firmware execution snapshots, validated multi-MCU clock
and actual pulse bounds, safe Z-reference backend, residual toolpath
generation with extrusion-state reconciliation, and machine tests.
Never resume an abrupt shutdown from an estimated position alone.

## Unit tests

```sh
python3 -m unittest discover -s test/print_recovery -v
```

Test journal durability, hash mutation, boundary lookup, disabled resume,
stale authorization guard, trapezoid interpolation, time gaps, and source
provenance before lookahead flush. No physical accuracy or integration
guarantee is established by these tests.
