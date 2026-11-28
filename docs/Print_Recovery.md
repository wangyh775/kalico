# Experimental print recovery (v0.1 development)

Host-only journal prototype. No MCU reflashing. No automatic movement,
heating, homing or resume is implemented. Not production ready.

## Configuration

```ini
[print_recovery]
state_file: ~/printer_data/config/print_recovery.json
checkpoint_interval: 5
```

The parent directory must exist and be writable. Use a dedicated file.
Enable only on a test machine. Removing this section disables the extra.

## Commands

- PRINT_RECOVERY_STATUS: report journal, observed progress and storage errors.
- PRINT_RECOVERY_SAVE: experimental explicit barrier, intended only as a
  standalone line in a test SD file; waits for queued motion, captures
  host modal state and the next byte offset. It changes motion continuity.
  Do not put it inside macros or call it interactively.
- PRINT_RECOVERY_DISCARD: discard journal when SD is inactive.

The journal contains dispatched byte offsets, latest direct G0/G1 planned
end time and host estimated print time. None is proof of actual deposition.
The explicit barrier is host-only and does not certify servo position.
The asynchronous writer may lose the newest record on abrupt process loss.
File size and mtime are diagnostic only, not a verified file identity.

## Recovery gate (not implemented)

Before allowing resume, implement immutable file hash and line boundary
validation, reliable executed-motion bounds across MCUs, modal and runtime
state restoration (mesh, heaters, fan, pressure advance and macros),
safe Z referencing and clearance before XY homing, extrusion validation,
and explicit local operator confirmation. Refuse uncertain partial moves
rather than replay them. Do not bypass shutdown protections.

## Test plan

Use cold/dry motion with no workpiece initially. Compare dispatched and
planned offsets with actual motion; test intentional pause, restart,
shutdown, cancellation, fresh print, malformed journal, failed writes,
and multiple consecutive restarts. Verify a failed or stale journal
cannot cause motion. Measure reactor overhead and queue stalls with and
without the extra before enabling it on a live PEEK job.
