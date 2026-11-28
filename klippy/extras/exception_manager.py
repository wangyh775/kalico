# exception manager for klippy
#
# Copyright (C) 2025-2030  Scott Huang <shili.huang@snapmaker.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# Ported from Snapmaker/u1-klipper, klippy/exception_manager.py
# Upstream blob: 6b5be5cd575181f8f6eebaa6d868b3ed0e58c388
import copy
import logging

EXCEPTION_PERSISTENT_FILE = 'exception_persistent.json'

class ExceptionList:
    MODULE_ID_MOTION                     = 522
    MODULE_ID_TOOLHEAD                   = 523
    MODULE_ID_CAMERA                     = 524
    MODULE_ID_FEEDING                    = 525
    MODULE_ID_HEATER_BED                 = 526
    MODULE_ID_CAVITY                     = 527
    MODULE_ID_HOMING                     = 528
    MODULE_ID_GCODE                      = 529
    MODULE_ID_PROBE_OR_CALIBRATION       = 530
    MODULE_ID_PRINT_FILE                 = 531
    MODULE_ID_DEFECT_DETECTION           = 532
    MODULE_ID_PURIFIER                   = 533
    MODULE_ID_SYSTEM                     = 2052

    # TOOLHEAD
    CODE_TOOLHEAD_FILAMENT_RUNOUT = 0

    # FEEDING
    CODE_FEEDING_GENERIC                    = 0
    CODE_FEEDING_MOTOR_SPEED                = 1
    CODE_FEEDING_WHEEL_SPEED                = 2
    CODE_FEEDING_NO_FILAMENT                = 3

    def __init__(self):
        pass

class ExceptionManager:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.webhooks = self.printer.lookup_object('webhooks')

        # Stock Moonraker does not implement U1's raise_exception RPC.
        self.allow_moonraker_throw = config.getboolean('vendor_remote_notifications', False)

        self.exceptions = []
        self.reported_exceptions = []
        self.last_exception = None
        self.sequence = 0
        self.async_exceptions = []
        self.list = ExceptionList()
        self.printer.register_event_handler('klippy:analyze_shutdown', self._native_shutdown)

        self.gcode.register_command('RAISE_EXCEPTION', self.cmd_RAISE_EXCEPTION)
        self.gcode.register_command('CLEAR_EXCEPTION', self.cmd_CLEAR_EXCEPTION)
        self.gcode.register_command('QUERY_EXCEPTION', self.cmd_QUERY_EXCEPTION, when_not_ready=True)

        self.async_handle_timer = self.reactor.register_timer(self._handle_async_exception)


    def _native_shutdown(self, message, details):
        # Cache diagnostics only; do not alter native shutdown handling.
        try:
            self.raise_exception(self.list.MODULE_ID_SYSTEM, 0, 0,
                                 str(message), oneshot=1, level=3)
        except Exception:
            logging.exception("Exception observer failed")

    @staticmethod
    def _parse_basic_code(coded_string):
        try:
            parts = coded_string.split('-')
            if len(parts) != 3:
                logging.warning(f"Expected 3-part format without level, got: {coded_string}")
                return None
            return {
                "id": int(parts[0]),
                "index": int(parts[1]),
                "code": int(parts[2])
            }
        except ValueError as e:
            logging.exception(f"Failed to parse basic_code string: {coded_string}")
            return None

    @staticmethod
    def _parse_structured_code(coded_string):
        try:
            parts = coded_string.split('-')
            if len(parts) != 4:
                logging.warning(f"Expected 4-part format, got: {coded_string}")
                return None
            return {
                "level": int(parts[0]),
                "id": int(parts[1]),
                "index": int(parts[2]),
                "code": int(parts[3])
            }
        except ValueError as e:
            logging.exception(f"Failed to parse structured_coded string: {coded_string}")
            return None

    def _validate_coded_key(self, key):
        if not key.replace('-', '').isdigit():
            logging.warning(f"Invalid key contains non-digit characters: {key}")
            return False

        parsed = self._parse_basic_code(key)
        if parsed is None:
            return False

        return True

    def _handle_async_exception(self, eventtime):
        # got one exception from queue to raise it to moonraker
        # must be attention to the order of exceptions
        if not self.async_exceptions:
            return self.reactor.NEVER
        id, index, code, message, oneshot, level, is_persistent = self.async_exceptions.pop(0)
        self.raise_exception(id, index, code, message, oneshot, level, is_persistent)
        if len(self.async_exceptions) > 0:
            return eventtime + 0.001
        return self.reactor.NEVER

    def is_allowed_to_throw_to_moonraker(self):
        return self.allow_moonraker_throw

    def raise_exception_async(self, id, index, code, message, oneshot=1, level=None, is_persistent=0, action=None):
        action_levels = {
            'none': 1,
            'pause': 2,
            'pause_runout': 2,
            'cancel': 3
        }
        level = level if level is not None else action_levels.get(action, 3)
        if is_persistent:
            raise self.printer.command_error('Persistent U1 exceptions are not supported by this port')
        if len(self.async_exceptions) >= 256:
            logging.warning('U1 exception queue full; dropping notification')
            return
        self.async_exceptions.append((id, index, code, message, oneshot, level, is_persistent))
        self.reactor.update_timer(self.async_handle_timer, self.reactor.NOW)

    def raise_exception(self, id, index, code, message, oneshot=1, level=3, is_persistent=0):
        if is_persistent:
            raise self.printer.command_error('Persistent U1 exceptions are not supported by this port')
        if not oneshot:
            duplicate, updated = False, False
            # cache = {'id': id, 'index': index, 'code': code, 'level': level, 'message': message}
            for e in self.exceptions:
                try:
                    if (e['id'] == id and e['index'] == index and e['code'] == code):
                        if e['level'] == level and e['message'] == message:
                            duplicate = True
                        else:
                            e.update({'level': level, 'message': message})
                            updated = True
                        break
                except KeyError:
                    continue

            if not duplicate and not updated:
                self.exceptions.append({
                    'id': id, 'index': index, 'code': code,
                    'level': level, 'message': message
                })

        self.sequence += 1
        self.last_exception = dict(id=id, index=index, code=code, level=level,
                                   message=message, oneshot=oneshot, sequence=self.sequence)
        logging.info(f"Raising exception: id:{id} index:{index} code:{code} oneshot:{oneshot} level:{level} is_persistent:{is_persistent}, message: {message}")

        if self.is_allowed_to_throw_to_moonraker():
            try:
                self.webhooks.call_remote_method('raise_exception', id=id, index=index,
                                                code=code, message=message, oneshot=oneshot, level=level)
            except self.printer.command_error:
                logging.exception("moonraker didn't response remote method: raise_exception")
    # TODO: Integrate this logic into the _handle_async_exception function for centralized exception handling
    def clear_exception(self, id, index, code, gcmd=None):
        excep = {'id': id, 'index': index, 'code': code}

        to_remove = [ex for ex in self.exceptions
                    if all(ex.get(k) == v for k, v in excep.items())]

        if to_remove:
            for ex in to_remove:
                self.exceptions.remove(ex)


        if self.is_allowed_to_throw_to_moonraker():
            try:
                self.webhooks.call_remote_method('clear_exception', id=id, index=index, code=code)
            except self.printer.command_error:
                logging.exception("moonraker didn't response remote method: clear_exception")
        # else:
        #     logging.error("can only clear motion and toolhead exception on moonraker")
        if to_remove:
            logging.info(f'exception cleared: id:{id} index:{index} code:{code}')

        if gcmd and to_remove:
            gcmd.respond_raw(f'exception cleared: id:{id} index:{index} code:{code}')

    def has_exception(self, id, index, code):
        for ex in self.exceptions:
            if ex.get('id') == id and ex.get('index') == index and ex.get('code') == code:
                return True
        return False

    def get_status(self, eventtime):
        if self.reported_exceptions != self.exceptions:
            self.reported_exceptions = copy.deepcopy(self.exceptions)
        return {'exceptions': self.reported_exceptions,
                'last_exception': copy.deepcopy(self.last_exception), 'sequence': self.sequence}

    def cmd_RAISE_EXCEPTION(self, gcmd):
        id = gcmd.get_int('ID', self.list.MODULE_ID_MOTION)
        index = gcmd.get_int('INDEX')
        code = gcmd.get_int('CODE')
        oneshot = gcmd.get_int('ONESHOT', 1)
        level = gcmd.get_int('LEVEL', 3)
        is_persistent = gcmd.get_int('IS_PERSISTENT', 0)
        message = gcmd.get('MSG', None)
        if message is None:
            message = f'exception id:{id} index:{index} code:{code} oneshot:{oneshot} level:{level} is_persistent:{is_persistent}'
        self.raise_exception(id, index, code, message, oneshot, level, is_persistent)
        gcmd.respond_raw(message)

    def cmd_CLEAR_EXCEPTION(self, gcmd):
        id = gcmd.get_int('ID')
        index = gcmd.get_int('INDEX')
        code = gcmd.get_int('CODE')
        self.clear_exception(id, index, code, gcmd)
        # gcmd.respond_info(f'clear exception id:{id} index:{index} code:{code}')

    def cmd_QUERY_EXCEPTION(self, gcmd):
        for e in self.exceptions:
            gcmd.respond_info(f"{e['level']:04d}-{e['id']:04d}-{e['index']:04d}-{e['code']:04d}, message: {e['message']}")

def load_config(config):
    return ExceptionManager(config)
