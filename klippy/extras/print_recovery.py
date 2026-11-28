# Experimental host-side print recovery journal.
# This file may be distributed under the terms of the GNU GPLv3 license.
import copy
import json
import logging
import os
import tempfile
import threading
import time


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


class PrintRecovery:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.sd = self.printer.load_object(config, "virtual_sdcard")
        self.path = os.path.abspath(os.path.expanduser(config.get("state_file")))
        self.interval = config.getfloat("checkpoint_interval", 5., minval=1.)
        self.record = None
        self.pending = None
        self.cv = threading.Condition()
        self.write_error = None
        self.active = False
        self.generation = 0
        self.sequence = 0
        self.candidate = None
        self.frozen = False
        self.closed = False
        try:
            with open(self.path) as stream:
                self.record = json.load(stream)
            if not isinstance(self.record, dict) or self.record.get("version") != 1:
                raise ValueError("invalid recovery journal")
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
            ("print_stats:complete_printing", self._finish),
            ("print_stats:cancelled_printing", self._finish),
            ("virtual_sdcard:reset_file", self._finish),
            ("print_stats:error_printing", self._error),
            ("klippy:analyze_shutdown", self._shutdown),
            ("klippy:disconnect", self._disconnect),
            ("virtual_sdcard:recovery_line", self._line),
        ):
            self.printer.register_event_handler(event, handler)
        for name in ("STATUS", "SAVE", "DISCARD"):
            self.gcode.register_command("PRINT_RECOVERY_" + name,
                                        getattr(self, "cmd_" + name))

    def _writer(self):
        while True:
            with self.cv:
                while self.pending is None and not self.closed:
                    self.cv.wait()
                if self.pending is None and self.closed:
                    return
                record = self.pending
                self.pending = None
            try:
                write_atomic(self.path, record)
                with self.cv:
                    self.write_error = None
            except Exception as exc:
                logging.exception("Print recovery journal write failed")
                with self.cv:
                    self.write_error = str(exc)

    def _publish(self, record):
        self.record = record
        with self.cv:
            self.pending = copy.deepcopy(record)
            self.cv.notify()

    def _start(self):
        if self.active:
            return
        self.generation += 1
        self.active = True
        self.frozen = False
        self.candidate = None
        path = self.sd.file_path()
        if not path:
            self.active = False
            return
        try:
            st = os.fstat(self.sd.current_file.fileno())
            self._publish(dict(version=1, state="tracking", filename=path,
                               file_size=st.st_size, mtime_ns=st.st_mtime_ns,
                               checkpoint=None, observed=None))
            self.reactor.update_timer(self.timer, self.reactor.NOW)
        except Exception:
            self.active = False
            logging.exception("Print recovery start failed")

    def _line(self, offset, line):
        # This hook runs after dispatch, not after physical execution.
        if not self.active or self.frozen:
            return
        # Track direct linear moves only; macros and other commands are not
        # certified by this observation. Avoid callbacks on slicer comments.
        command = line.split(';', 1)[0].strip().upper().split()
        if not command or command[0] not in ('G0', 'G1'):
            return
        try:
            self.sequence += 1
            seq, generation = self.sequence, self.generation
            tool = self.printer.lookup_object("toolhead")
            gm = self.printer.lookup_object("gcode_move")
            position = list(gm.last_position)
            def planned(print_time):
                if (self.active and not self.frozen
                        and generation == self.generation):
                    if self.candidate and seq < self.candidate["sequence"]:
                        return
                    self.candidate = dict(offset=offset, sequence=seq,
                                          planned_end=print_time,
                                          position=position)
            tool.register_lookahead_callback(planned)
        except Exception:
            logging.exception("Print recovery line tracking failed")

    def _tick(self, eventtime):
        if not self.active or self.frozen:
            return self.reactor.NEVER
        try:
            tool = self.printer.lookup_object("toolhead")
            status = tool.get_status(eventtime)
            record = dict(self.record)
            record["observed"] = dict(
                dispatched_offset=self.sd.file_position,
                estimated_print_time=status["estimated_print_time"],
                latest_planned=self.candidate)
            self._publish(record)
        except Exception:
            logging.exception("Print recovery sampling failed")
        return eventtime + self.interval

    def _finish(self):
        if not self.active and not self.frozen and (
            not self.record or self.record.get("state") == "discarded"
        ):
            return
        self.active = self.frozen = False
        self.generation += 1
        self.candidate = None
        self.reactor.update_timer(self.timer, self.reactor.NEVER)
        self._publish(dict(version=1, state="discarded"))

    def _error(self):
        self._shutdown("G-code execution error", {})

    def _shutdown(self, msg, details):
        if not self.active or self.frozen:
            return
        self.frozen = True
        record = dict(self.record)
        record.update(state="interrupted", fault=str(msg),
                      fault_time=time.time(),
                      dispatched_offset=self.sd.file_position,
                      latest_planned=self.candidate)
        self._publish(record)

    def _disconnect(self):
        if self.active and not self.frozen:
            self._shutdown("Host disconnect", {})
        with self.cv:
            self.closed = True
            self.cv.notify()
        self.worker.join(timeout=2.)

    def get_status(self, eventtime):
        return dict(record=self.record, active=self.active,
                    write_error=self.write_error, resume_supported=False)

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
        # Only an explicit line-boundary barrier from the SD stream is valid.
        if not self.active or self.frozen or not self.sd.is_cmd_from_sd():
            raise gcmd.error("SAVE must be called directly from an active SD file")
        tool = self.printer.lookup_object("toolhead")
        tool.wait_moves()
        if self.printer.is_shutdown() or self.frozen or not self.active:
            raise gcmd.error("Interrupted while waiting for moves")
        gm = self.printer.lookup_object("gcode_move")
        record = dict(self.record)
        record["checkpoint"] = dict(
            offset=self.sd.get_file_position(),
            position=list(gm.last_position),
            base_position=list(gm.base_position),
            homing_position=list(gm.homing_position),
            absolute_coord=gm.absolute_coord,
            absolute_extrude=gm.absolute_extrude,
            speed=gm.speed, speed_factor=gm.speed_factor,
            extrude_factor=gm.extrude_factor,
            toolhead=dict(tool.get_status(self.reactor.monotonic())),
            confidence="host_barrier_only")
        self._publish(record)
        gcmd.respond_info("Recovery checkpoint queued; not a resume authorization")


def load_config(config):
    return PrintRecovery(config)
