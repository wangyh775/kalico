# Experimental host-side print recovery journal.
# This file may be distributed under the terms of the GNU GPLv3 license.
import bisect
import collections
import copy
import fcntl
import hashlib
import math
import json
import logging
import os
import tempfile
import threading
import time
import uuid


def write_atomic(path, record):
    directory = os.path.dirname(path)
    fd, tmp = tempfile.mkstemp(prefix=".recovery-", dir=directory)
    try:
        with os.fdopen(fd, "w") as stream:
            json.dump(record, stream, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, path)
        dfd = os.open(directory, os.O_RDONLY)
        try:
            os.fsync(dfd)
        finally:
            os.close(dfd)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def file_identity(stat):
    return [stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns,
            stat.st_ctime_ns]


def hash_file(path, expected=None):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        before = file_identity(os.fstat(stream.fileno()))
        if expected is not None and before != expected:
            raise ValueError('G-code file identity changed')
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
        if before != file_identity(os.fstat(stream.fileno())):
            raise ValueError('G-code file changed during hashing')
    if before != file_identity(os.stat(path)):
        raise ValueError('G-code file replaced during hashing')
    return digest.hexdigest()


def planned_bounds(history, print_time):
    # These are planned-time candidates, never proof of completed motion.
    if print_time is None or not history:
        return {'before': None, 'after': None}
    index = bisect.bisect_right([m['planned_end'] for m in history], print_time)
    return {'before': history[index - 1] if index else None,
            'after': history[index] if index < len(history) else None}


def locate_segment(history, print_time):
    """Locate a nominal trapezoid segment without claiming execution."""
    bounds = planned_bounds(history, print_time)
    segment = bounds["after"]
    if segment is None or print_time is None:
        return {"kind": "outside_retained_history", "bounds": bounds}
    start = segment["planned_start"]
    if print_time < start:
        return {"kind": "gap_or_untracked", "bounds": bounds}
    t = print_time - start
    ta, tc, td = segment["durations"]
    v0, vc, ve = segment["velocities"]
    accel = segment["acceleration"]
    if t <= ta:
        distance = v0 * t + .5 * accel * t * t
    elif t <= ta + tc:
        distance = .5 * (v0 + vc) * ta + vc * (t - ta)
    else:
        dt = min(td, t - ta - tc)
        distance = (.5 * (v0 + vc) * ta + vc * tc
                    + vc * dt - .5 * accel * dt * dt)
    fraction = min(1., max(0., distance / segment["distance"]))
    position = [a + (b-a) * fraction
                for a, b in zip(segment["start_position"], segment["end_position"])]
    return {"kind": "planned_segment_only", "segment": segment,
            "fraction": fraction, "nominal_position": position,
            "remaining_distance": segment["distance"] * (1. - fraction),
            "bounds": bounds}


class PrintRecovery:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.sd = self.printer.load_object(config, "virtual_sdcard")
        self.path = os.path.abspath(os.path.expanduser(config.get("state_file")))
        self.interval = config.getfloat("checkpoint_interval", 5., minval=1.)
        self.allow_resume = config.getboolean('allow_experimental_resume', False)
        self.position_tolerance = config.getfloat('position_tolerance', 0.02,
                                                   above=0., maxval=0.05)
        self.temperature_tolerance = config.getfloat('temperature_tolerance', 5.,
                                                      above=0., maxval=10.)
        self.record = None
        self.pending = None
        self.cv = threading.Condition()
        self.write_error = None
        self.active = False
        self.generation = 0
        self.sequence = 0
        self.candidate = None
        self.motion_errors = 0
        self.completion_pending = False
        self.mcu_reports = {}
        self.history = collections.deque(maxlen=config.getint(
            'motion_history_size', 4096, minval=128, maxval=32768))
        self.durable = None
        self.check_result = None
        self.checking = False
        self.frozen = False
        self.closed = False
        self.held_guard = False
        try:
            self.lock_stream = open(self.path + '.lock', 'a')
            fcntl.flock(self.lock_stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            if hasattr(self, 'lock_stream'):
                self.lock_stream.close()
            raise config.error('Recovery journal unavailable: %s' % exc)
        try:
            with open(self.path) as stream:
                self.record = json.load(stream)
            if not isinstance(self.record, dict) or self.record.get("version") != 1:
                raise ValueError("invalid recovery journal")
            self.durable = self.record
            self.held_guard = self.record.get('state') == 'held'
            if self.record.get("state") in ("tracking", "eof_pending"):
                self.record = dict(self.record, state="interrupted",
                                   fault="Previous host session ended without final record")
        except FileNotFoundError:
            pass
        except Exception:
            logging.exception("Invalid print recovery journal")
            self.record = None
            self.write_error = "Invalid journal"
        self.worker = threading.Thread(target=self._writer, daemon=True)
        self.worker.start()
        self.timer = self.reactor.register_timer(self._tick)
        for event, handler in (
            ("print_stats:start_printing", self._start),
            ("print_stats:complete_printing", self._complete),
            ("print_stats:cancelled_printing", self._finish),
            ("virtual_sdcard:reset_file", self._finish),
            ("print_stats:error_printing", self._error),
            ("klippy:analyze_shutdown", self._shutdown),
            ("klippy:disconnect", self._disconnect),
            ("klippy:ready", self._ready),
            ("mcu:recovery_shutdown_report", self._mcu_report),
            ("virtual_sdcard:recovery_error", self._dispatch_error),
            ("virtual_sdcard:recovery_before_resume", self._before_resume),
        ):
            self.printer.register_event_handler(event, handler)
        for name in ("STATUS", "SAVE", "HOLD", "CHECK", "RESUME", "DISCARD"):
            self.gcode.register_command("PRINT_RECOVERY_" + name,
                                        getattr(self, "cmd_" + name),
                                        name == "STATUS")

    def _ready(self):
        self.printer.lookup_object('toolhead').recovery_tracker = self

    def _writer(self):
        hashed_job, digest, hash_error = None, None, None
        while True:
            with self.cv:
                while self.pending is None and not self.closed:
                    self.cv.wait()
                if self.pending is None and self.closed:
                    self.lock_stream.close()
                    return
                record = self.pending
                self.pending = None
            try:
                job = record.get('job_id')
                if job and job != hashed_job:
                    hashed_job, digest, hash_error = job, None, None
                    try:
                        digest = hash_file(record['filename'], record['file_identity'])
                    except (OSError, ValueError) as exc:
                        hash_error = str(exc)
                if job:
                    record['sha256'] = digest
                    record['hash_error'] = hash_error
                write_atomic(self.path, record)
                with self.cv:
                    self.durable = record
                    self.write_error = None
            except Exception as exc:
                logging.exception("Print recovery journal write failed")
                with self.cv:
                    self.write_error = str(exc)

    def _publish(self, record):
        record = dict(record, revision=uuid.uuid4().hex)
        if record.get('state') == 'held':
            self.held_guard = True
        self.record = record
        self.check_result = None
        with self.cv:
            self.pending = copy.deepcopy(record)
            self.cv.notify()

    def _wait_durable(self, revision):
        deadline = self.reactor.monotonic() + 10.
        while True:
            with self.cv:
                durable, error = self.durable, self.write_error
            if durable and durable.get('revision') == revision and not error:
                return
            if error or self.reactor.monotonic() >= deadline or self.printer.is_shutdown():
                raise self.gcode.error('Recovery journal not durable; refusing SD start')
            self.reactor.pause(self.reactor.monotonic() + 0.05)

    def _before_resume(self):
        # Invalidate a held authorization before ANY SD dispatch, even M24.
        if not self.held_guard:
            return
        if self.record.get('state') == 'held':
            self._publish(dict(self.record, state='tracking', checkpoint=None))
            if self.active:
                self.frozen = True
        self._wait_durable(self.record['revision'])
        self.held_guard = False

    def _start(self):
        if self.active:
            if self.frozen or self.record.get('state') == 'held':
                self.frozen = False
                self.history.clear()
                self.candidate = None
                self.generation += 1
                self._publish(dict(self.record, state='tracking', checkpoint=None))
                self.reactor.update_timer(self.timer, self.reactor.NOW)
            return
        self.generation += 1
        self.active = True
        self.frozen = False
        self.candidate = None
        self.history.clear()
        self.completion_pending = False
        self.mcu_reports = {}
        self.motion_errors = 0
        path = self.sd.file_path()
        if not path:
            self.active = False
            return
        try:
            st = os.fstat(self.sd.current_file.fileno())
            self._publish(dict(version=1, state="tracking", filename=path,
                               job_id=uuid.uuid4().hex,
                               file_identity=file_identity(st),
                               file_size=st.st_size, mtime_ns=st.st_mtime_ns,
                               checkpoint=None, observed=None))
            self.reactor.update_timer(self.timer, self.reactor.NOW)
        except Exception:
            self.active = False
            logging.exception("Print recovery start failed")

    def note_queued_move(self, move):
        # Attach provenance before lookahead can synchronously flush this move.
        if not self.active or self.frozen:
            return
        try:
            source = None
            if self.sd.is_cmd_from_sd() and self.sd.recovery_source_line:
                line = self.sd.recovery_source_line
                source = dict(start_offset=self.sd.file_position,
                              next_offset=self.sd.get_file_position(),
                              command=line[:256],
                              direct_linear=line.split(';', 1)[0].strip()
                              .upper().split()[:1] in (['G0'], ['G1']))
            move.recovery_source = (self.generation, source)
        except Exception:
            self.motion_errors += 1
            logging.exception("Recovery move provenance failed")

    def note_planned_move(self, move, start_time, end_time):
        if not self.active or self.frozen:
            return
        try:
            generation, source = getattr(move, 'recovery_source', (-1, None))
            if generation != self.generation:
                source = None
            self.sequence += 1
            self.candidate = dict(
                sequence=self.sequence, source=source,
                offset=source['next_offset'] if source else None,
                planned_start=start_time, planned_end=end_time,
                start_position=list(move.start_pos), end_position=list(move.end_pos),
                durations=[move.accel_t, move.cruise_t, move.decel_t],
                velocities=[move.start_v, move.cruise_v, move.end_v],
                acceleration=move.accel, distance=move.move_d)
            self.history.append(self.candidate)
        except Exception:
            self.motion_errors += 1
            logging.exception("Recovery planned segment tracking failed")

    def _tick(self, eventtime):
        if not self.active or self.frozen or self.record.get('state') == 'held':
            return self.reactor.NEVER
        try:
            tool = self.printer.lookup_object("toolhead")
            status = tool.get_status(eventtime)
            if self.completion_pending and not self.printer.is_shutdown():
                if (tool.lookahead.get_last() is None and
                        status["estimated_print_time"] >= status["print_time"] + 0.25):
                    self._finish()
                    return self.reactor.NEVER
            record = dict(self.record)
            record["observed"] = dict(
                dispatched_offset=self.sd.file_position,
                estimated_print_time=status["estimated_print_time"],
                latest_planned=self.candidate,
                motion_errors=self.motion_errors,
                planned_location=locate_segment(list(self.history),
                                                status["estimated_print_time"]))
            if self.completion_pending:
                record["state"] = "eof_pending"
            self._publish(record)
        except Exception:
            logging.exception("Print recovery sampling failed")
        return eventtime + self.interval

    def _complete(self):
        # EOF on the host does not mean the MCU queue is empty.
        if not self.active or self.frozen:
            return
        self.completion_pending = True
        self._publish(dict(self.record, state='eof_pending'))
        self.reactor.update_timer(self.timer, self.reactor.NOW)

    def _finish(self):
        if not self.active and not self.frozen and (
            not self.record or self.record.get("state") == "discarded"
        ):
            return
        self.active = self.frozen = False
        self.completion_pending = False
        self.generation += 1
        self.candidate = None
        self.reactor.update_timer(self.timer, self.reactor.NEVER)
        self._publish(dict(version=1, state="discarded"))

    def _dispatch_error(self, msg):
        if self.active:
            self.sd.must_pause_work = True
            self._shutdown("G-code execution error", {"reason": str(msg)})

    def _error(self):
        self._shutdown("G-code execution error", {})

    def _shutdown(self, msg, details):
        if not self.active or self.frozen:
            return
        self.frozen = True
        record = dict(self.record)
        clock = details.get("shutdown_clock")
        mcu_name = details.get("mcu")
        print_time = None
        if clock is not None and mcu_name is not None:
            try:
                for _, mcu in self.printer.lookup_objects("mcu"):
                    if mcu.get_name() == mcu_name:
                        print_time = mcu.clock_to_print_time(clock)
                        break
            except Exception:
                logging.exception("Recovery shutdown clock conversion failed")
        record.update(state="interrupted", fault=str(msg),
                      fault_time=time.time(),
                      fault_reason=str(details.get("reason", "")),
                      fault_mcu=mcu_name, shutdown_clock=clock,
                      shutdown_print_time=print_time,
                      dispatched_offset=self.sd.file_position,
                      latest_planned=self.candidate,
                      fault_bounds=planned_bounds(list(self.history), print_time),
                      fault_location=locate_segment(list(self.history), print_time),
                      motion_errors=self.motion_errors,
                      recovery_grade="diagnostic_only")
        self._publish(record)
        if mcu_name is not None:
            self._mcu_report(details)

    def _mcu_report(self, details):
        # Late MCU reports are kept separately; no assumption of simultaneous stop.
        if not self.active or not self.record or self.record.get("state") != "interrupted":
            return
        name = details.get("mcu")
        if name is None or name in self.mcu_reports:
            return
        report = dict(reason=str(details.get("reason", "")),
                      clock=details.get("shutdown_clock"), print_time=None)
        try:
            for _, mcu in self.printer.lookup_objects("mcu"):
                if mcu.get_name() == name and report["clock"] is not None:
                    report["print_time"] = mcu.clock_to_print_time(report["clock"])
                    break
            report["location"] = locate_segment(list(self.history), report["print_time"])
            if report["print_time"] is not None:
                report["planned_stepper_samples"] = self._planned_stepper_samples(
                    name, report["print_time"])
        except Exception:
            logging.exception("Recovery MCU diagnostic failed")
        self.mcu_reports[name] = report
        record = dict(self.record, mcu_reports=dict(self.mcu_reports),
                      configured_mcus=[m.get_name() for _, m in self.printer.lookup_objects("mcu")])
        self._publish(record)


    def _planned_stepper_samples(self, mcu_name, print_time):
        # Historical stepcompress data is planned pulse history, not MCU ACKs.
        # Report only samples bracketed by a retained compressed step run.
        tool = self.printer.lookup_object("toolhead")
        steppers = list(tool.get_kinematics().get_steppers())
        extruder = self.printer.lookup_object(tool.get_status(
            self.reactor.monotonic())["extruder"], None)
        extruder_stepper = getattr(extruder, "extruder_stepper", None)
        if extruder_stepper is not None:
            steppers.append(extruder_stepper.stepper)
        samples = {}
        for stepper in steppers:
            mcu = stepper.get_mcu()
            if mcu.get_name() != mcu_name:
                continue
            name = stepper.get_name()
            try:
                clock = mcu.print_time_to_clock(print_time)
                data, count = stepper.dump_steps(1, max(0, clock - 1), clock + 1)
                if not count or not data[0].first_clock <= clock <= data[0].last_clock:
                    samples[name] = {"available": False}
                    continue
                count = stepper.get_past_mcu_position(print_time)
                samples[name] = {"available": True, "planned_pulses": count,
                                 "source": "host_stepcompress"}
            except Exception:
                samples[name] = {"available": False}
                logging.exception("Recovery step history unavailable: %s", name)
        return samples

    def _disconnect(self):
        if self.active and not self.frozen and self.record.get("state") != "held":
            self._shutdown("Host disconnect", {})
        with self.cv:
            self.closed = True
            self.cv.notify()
        self.worker.join(timeout=2.)

    def get_status(self, eventtime):
        with self.cv:
            durable = self.durable
            write_error = self.write_error
        return dict(record=self.record, durable_record=durable,
                    active=self.active, checking=self.checking,
                    check_result=self.check_result,
                    write_error=write_error,
                    resume_supported=self.allow_resume,
                    durable_current=bool(durable and self.record and
                        durable.get("revision") == self.record.get("revision")))

    def cmd_STATUS(self, gcmd):
        gcmd.respond_info(json.dumps(self.get_status(self.reactor.monotonic()),
                                     ensure_ascii=False))

    def cmd_DISCARD(self, gcmd):
        if self.sd.is_active():
            raise gcmd.error("Cannot discard while a job is running")
        self.active = self.frozen = False
        self.generation += 1
        self.reactor.update_timer(self.timer, self.reactor.NEVER)
        self._publish(dict(version=1, state="discarded"))

    def cmd_SAVE(self, gcmd):
        # Nested macro invocations must not publish a mid-command boundary.
        if (not self.active or self.frozen or not self.sd.is_cmd_from_sd()
                or getattr(self.sd, "recovery_source_line", "").split(";", 1)[0].strip().upper()
                != "PRINT_RECOVERY_SAVE"):
            raise gcmd.error("SAVE must be called directly from an active SD file")
        self._save_barrier(gcmd, self.sd.get_file_position(), False)

    def cmd_HOLD(self, gcmd):
        if (not self.active or self.frozen or not self.sd.is_active()
                or self.sd.is_cmd_from_sd()):
            raise gcmd.error("HOLD requires an active SD job and external command")
        self.sd.do_pause()
        self._save_barrier(gcmd, self.sd.file_position, True)

    def _save_barrier(self, gcmd, offset, hold):
        tool = self.printer.lookup_object("toolhead")
        tool.wait_moves()
        if (self.printer.is_shutdown() or self.frozen or not self.active or
                self.completion_pending or self.sd.current_file is None):
            raise gcmd.error("Interrupted while waiting for moves")
        gm = self.printer.lookup_object("gcode_move")
        record = dict(self.record)
        record["checkpoint"] = dict(
            offset=offset,
            position=list(gm.last_position),
            base_position=list(gm.base_position),
            homing_position=list(gm.homing_position),
            absolute_coord=gm.absolute_coord,
            absolute_extrude=gm.absolute_extrude,
            speed=gm.speed, speed_factor=gm.speed_factor,
            extrude_factor=gm.extrude_factor,
            toolhead=dict(tool.get_status(self.reactor.monotonic())),
            confidence="host_barrier_only")
        now = self.reactor.monotonic()
        runtime = {}
        for name in ("bed_mesh", "fan", "input_shaper", "print_stats",
                     tool.get_status(now)["extruder"]):
            obj = self.printer.lookup_object(name, None)
            if obj is not None and hasattr(obj, "get_status"):
                runtime[name] = obj.get_status(now)
        shaper = self.printer.lookup_object("input_shaper", None)
        if shaper is not None:
            runtime["shaper_state"] = [list(axis.get_shaper()) for axis in shaper.shapers]
        heaters = self.printer.lookup_object("heaters", None)
        if heaters is not None:
            runtime["heaters"] = {name: heaters.lookup_heater(name).get_status(now)
                                  for name in heaters.get_all_heaters()}
        record["checkpoint"]["runtime"] = runtime
        config = self.printer.lookup_object("configfile").get_status(now)
        record["checkpoint"]["config_digest"] = hashlib.sha256(json.dumps(
            config["config"], sort_keys=True).encode()).hexdigest()
        if hold:
            record["state"] = "held"
            self.reactor.update_timer(self.timer, self.reactor.NEVER)
        self._publish(record)
        gcmd.respond_info("Recovery checkpoint queued; wait for durable_record before restart")

    def cmd_CHECK(self, gcmd):
        if self.sd.is_active() or self.checking:
            raise gcmd.error("CHECK requires idle SD and no pending check")
        with self.cv:
            record = self.durable
            error = self.write_error
        if (error or not record or not self.record or
                record.get("revision") != self.record.get("revision") or
                record.get("state") not in ("held", "interrupted", "tracking", "eof_pending")):
            raise gcmd.error("No readable durable recovery record")
        if not record.get("sha256"):
            raise gcmd.error("Missing source digest")
        if record.get("state") == "held" and not record.get("checkpoint"):
            raise gcmd.error("Missing explicit checkpoint")
        self.checking = True
        self.check_result = None
        def verify():
            try:
                identity = file_identity(os.stat(record["filename"]))
                digest = hash_file(record["filename"], identity)
                checkpoint = record.get("checkpoint")
                offset = checkpoint["offset"] if checkpoint else None
                with open(record["filename"], "rb") as stream:
                    if file_identity(os.fstat(stream.fileno())) != identity:
                        raise ValueError("File changed after hashing")
                    size = os.fstat(stream.fileno()).st_size
                    if offset is not None:
                        if not 0 < offset < size:
                            raise ValueError("Checkpoint offset outside file")
                        stream.seek(offset - 1)
                        if stream.read(1) != b"\n":
                            raise ValueError("Checkpoint is not a line boundary")
                if digest != record["sha256"]:
                    raise ValueError("G-code SHA-256 mismatch")
                result = dict(file_verified=True, offset=offset,
                              identity=identity, revision=record.get("revision"))
            except (OSError, ValueError, KeyError, TypeError) as exc:
                result = dict(file_verified=False, error=str(exc))
            def complete(eventtime):
                self.checking = False
                if (self.durable is record and self.record and
                        record.get("revision") == self.record.get("revision")):
                    self.check_result = result
            self.reactor.register_async_callback(complete)
        threading.Thread(target=verify, daemon=True).start()
        gcmd.respond_info("File verification queued; see PRINT_RECOVERY_STATUS")

    def _validate_prepared(self, gcmd, cp):
        # No homing, heating, movement or coordinate forcing in this module.
        now = self.reactor.monotonic()
        tool = self.printer.lookup_object("toolhead")
        gm = self.printer.lookup_object("gcode_move")
        st = tool.get_status(now)
        config = self.printer.lookup_object("configfile").get_status(now)
        digest = hashlib.sha256(json.dumps(config["config"],
                                           sort_keys=True).encode()).hexdigest()
        if digest != cp.get("config_digest") or config.get("save_config_pending"):
            raise gcmd.error("Printer configuration changed")
        if not set("xyz").issubset(st.get("homed_axes", "")):
            raise gcmd.error("All axes must be physically referenced")
        if (len(gm.last_position) != 4 or len(st['position']) != 4 or
                any(len(cp[k]) != 4 or not all(math.isfinite(v) for v in cp[k])
                    for k in ('position', 'base_position', 'homing_position')) or
                len(cp['toolhead']['position']) != 4):
            raise gcmd.error("Extra axes are not supported")
        if st["extruder"] != cp["toolhead"]["extruder"]:
            raise gcmd.error("Active extruder differs")
        for actual, expected in ((st["position"], cp["toolhead"]["position"]),
                                 (gm.last_position, cp["position"])):
            if any(not math.isfinite(a) or not math.isfinite(b)
                   or abs(a-b) > self.position_tolerance
                   for a,b in zip(actual[:3], expected[:3])):
                raise gcmd.error("Prepared XYZ differs from checkpoint")
        for key in ("max_velocity", "max_accel", "minimum_cruise_ratio",
                    "square_corner_velocity"):
            if st[key] != cp["toolhead"][key]:
                raise gcmd.error("Restore velocity limits first: " + key)
        runtime = cp["runtime"]
        shaper = self.printer.lookup_object("input_shaper", None)
        if shaper is not None:
            current_shaping = [list(axis.get_shaper()) for axis in shaper.shapers]
            if json.dumps(current_shaping) != json.dumps(runtime.get("shaper_state")):
                raise gcmd.error("Restore input shaping first")
        for name, keys in (("bed_mesh", ("profile_name", "mesh_min", "mesh_max",
                                        "probed_matrix", "mesh_matrix")),
                           ("fan", ("speed",)),
                           (st["extruder"], ("pressure_advance", "smooth_time"))):
            obj = self.printer.lookup_object(name, None)
            if name not in runtime:
                if obj is not None:
                    raise gcmd.error("Missing saved state: " + name)
                continue
            if obj is None:
                raise gcmd.error("Missing configured object: " + name)
            current = obj.get_status(now)
            for key in keys:
                if json.dumps(current.get(key)) != json.dumps(runtime[name].get(key)):
                    raise gcmd.error("Restore " + name + " " + key + " first")
        heaters = self.printer.lookup_object("heaters", None)
        saved = runtime.get("heaters", {})
        if heaters is None or set(heaters.get_all_heaters()) != set(saved):
            raise gcmd.error("Saved heater set differs")
        for name, value in saved.items():
            current = heaters.lookup_heater(name).get_status(now)
            target = value["target"]
            if (current["target"] != target or
                    (target > 0 and abs(current["temperature"] - target) >
                     self.temperature_tolerance)):
                raise gcmd.error("Restore and stabilize heater " + name)
        pause = self.printer.lookup_object("pause_resume", None)
        if pause is not None and pause.get_status(now)["is_paused"]:
            raise gcmd.error("Clear ordinary pause before recovery")
        if self.printer.is_shutdown():
            raise gcmd.error("Printer is shutdown")

    def cmd_RESUME(self, gcmd):
        if not self.allow_resume:
            raise gcmd.error("Experimental resume is disabled")
        if (self.active or self.sd.is_active() or self.sd.current_file is not None
                or self.checking or self.printer.is_shutdown()):
            raise gcmd.error("Resume requires a fresh idle host after restart")
        if (gcmd.get_int("CONFIRM", 0) != 1 or
                gcmd.get_int("MACHINE_VERIFIED", 0) != 1):
            raise gcmd.error("Explicit operator confirmation is required")
        with self.cv:
            record, error = self.durable, self.write_error
        check = self.check_result or {}
        if (error or not record or record.get("state") != "held"
                or not self.record or self.record.get("state") != "held"
                or not check.get("file_verified")
                or check.get("revision") != record.get("revision")
                or self.record.get("revision") != record.get("revision")):
            raise gcmd.error("Only a verified durable HOLD is resumable")
        cp = record["checkpoint"]
        source = record["filename"]
        root = os.path.realpath(self.sd.sdcard_dirname)
        if os.path.commonpath((root, os.path.realpath(source))) != root:
            raise gcmd.error("G-code file is outside SD directory")
        if file_identity(os.stat(source)) != check["identity"]:
            raise gcmd.error("File changed; run CHECK again")
        self.printer.lookup_object("toolhead").wait_moves()
        self._validate_prepared(gcmd, cp)
        # Consume authorization durably BEFORE opening or dispatching the file.
        self._publish(dict(record, state="consumed"))
        revision = self.record["revision"]
        self._wait_durable(revision)
        self.held_guard = False
        self._validate_prepared(gcmd, cp)
        self.sd._load_file(gcmd, os.path.relpath(source, self.sd.sdcard_dirname),
                           check_subdirs=True)
        try:
            if (file_identity(os.fstat(self.sd.current_file.fileno())) !=
                    check["identity"]):
                raise gcmd.error("File changed during load")
            self.sd.file_position = cp["offset"]
            gm = self.printer.lookup_object("gcode_move")
            key = "__print_recovery__"
            gm.saved_states[key] = {k: cp[k] for k in (
                "base_position", "homing_position", "absolute_coord",
                "absolute_extrude", "speed", "speed_factor", "extrude_factor")}
            gm.saved_states[key]["last_position"] = cp["position"]
            try:
                self.gcode.run_script_from_command(
                    "RESTORE_GCODE_STATE NAME=" + key + " MOVE=0")
            finally:
                gm.saved_states.pop(key, None)
            self.sd.do_resume()
        except Exception:
            self.sd._reset_file()
            raise
        gcmd.respond_info("Resuming verified HOLD at byte %d" % cp["offset"])


def load_config(config):
    return PrintRecovery(config)
