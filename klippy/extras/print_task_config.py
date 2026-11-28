# print task config info
# Ported from Snapmaker/u1-klipper, klippy/extras/print_task_config.py
# Upstream blob: 4bb776c22b8620bb58edaabfc1cb6c45ec6a4230
# This file may be distributed under the terms of the GNU GPLv3 license.
import ast
import copy
import json
import logging

# Single-head Kalico adapter. No RFID or vendor feeder dependencies.
PHYSICAL_EXTRUDER_NUM = 1
LOGICAL_EXTRUDER_NUM = 1
ENTANGLE_SENSITIVITY_LOW = 'low'
ENTANGLE_SENSITIVITY_MEDIUM = 'medium'
ENTANGLE_SENSITIVITY_HIGH = 'high'

DEFAULT_PRINT_TASK_CONFIG = {
    'filament_vendor': ['NONE'] * PHYSICAL_EXTRUDER_NUM,
    'filament_type': ['NONE'] * PHYSICAL_EXTRUDER_NUM,
    'filament_sub_type': ['NONE'] * PHYSICAL_EXTRUDER_NUM,
    'filament_color': [0xFFFFFFFF] * PHYSICAL_EXTRUDER_NUM,
    'filament_color_rgba': ['FFFFFFFF'] * PHYSICAL_EXTRUDER_NUM,
    'filament_color_multi': [
        {'nums': 1, 'alpha': 0xFF, 'mode': 0, 'colors': ['FFFFFF']}
        for _ in range(PHYSICAL_EXTRUDER_NUM)
    ],
    'filament_official': [False] * PHYSICAL_EXTRUDER_NUM,
    'filament_sku': [0] * PHYSICAL_EXTRUDER_NUM,
    'filament_edit': [True] * PHYSICAL_EXTRUDER_NUM,
    'filament_exist': [False] * PHYSICAL_EXTRUDER_NUM,
    'filament_soft': [False] * PHYSICAL_EXTRUDER_NUM,
    'extruder_map_table': [i for i in range(PHYSICAL_EXTRUDER_NUM)] + [0] * (LOGICAL_EXTRUDER_NUM - PHYSICAL_EXTRUDER_NUM),
    'extruders_used' : [False] * PHYSICAL_EXTRUDER_NUM,
    'extruders_replenished': [i for i in range(PHYSICAL_EXTRUDER_NUM)],
    'time_lapse_camera': False,
    'auto_bed_leveling': False,
    'flow_calibrate': False,
    'flow_calib_extruders': [True] * PHYSICAL_EXTRUDER_NUM,
    'shaper_calibrate': False,
    'auto_replenish_filament': False,
    'replenish_ignore_color' : False,
    'filament_entangle_detect': False,
    'filament_entangle_sen': ENTANGLE_SENSITIVITY_MEDIUM,
    'end_led_turn_off': False,
    'end_unload_filament': [False] * PHYSICAL_EXTRUDER_NUM,
    'reprint_info': {
        'auto_bed_leveling': False,
        'flow_calibrate': False,
        'flow_calib_extruders': [True] * PHYSICAL_EXTRUDER_NUM,
        'time_lapse_camera': False,
        'extruder_map_table': [i for i in range(PHYSICAL_EXTRUDER_NUM)] + [0] * (LOGICAL_EXTRUDER_NUM - PHYSICAL_EXTRUDER_NUM),
        'extruders_used' : [False] * PHYSICAL_EXTRUDER_NUM,
        'end_unload_filament': [False] * PHYSICAL_EXTRUDER_NUM,
    }
}



class PrintTaskConfig:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.print_task_config = copy.deepcopy(DEFAULT_PRINT_TASK_CONFIG)
        for key in ('auto_bed_leveling', 'flow_calibrate', 'shaper_calibrate',
                    'time_lapse_camera', 'filament_entangle_detect'):
            self.print_task_config[key] = config.getboolean(
                key, self.print_task_config[key])
        self.defaults = copy.deepcopy(self.print_task_config)
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command('SET_PRINT_PREFERENCES', self.cmd_SET_PRINT_PREFERENCES)
        self.gcode.register_command('GET_PRINT_TASK_CONFIG', self.cmd_GET_PRINT_TASK_CONFIG)
        self.gcode.register_command('RESET_PRINT_TASK_CONFIG', self.cmd_RESET_PRINT_TASK_CONFIG)

    def get_print_task_config(self):
        return copy.deepcopy(self.print_task_config)

    def get_status(self, eventtime=None):
        return self.get_print_task_config()

    def cmd_GET_PRINT_TASK_CONFIG(self, gcmd):
        gcmd.respond_info(json.dumps(self.get_print_task_config()))

    def cmd_RESET_PRINT_TASK_CONFIG(self, gcmd):
        stats = self.printer.lookup_object('print_stats', None)
        if stats is not None and stats.state in ('printing', 'paused'):
            raise gcmd.error("Task preferences locked during printing")
        self.print_task_config = copy.deepcopy(self.defaults)

    def cmd_SET_PRINT_PREFERENCES(self, gcmd):
        bed_level = gcmd.get_int('BED_LEVEL', None, minval=0, maxval=1)
        flow_calibrate = gcmd.get_int('FLOW_CALIBRATE', None, minval=0, maxval=1)
        flow_calibrate_extruders = gcmd.get('FLOW_CALIBRATE_EXTRUDERS', None)
        shaper_calibrate = gcmd.get_int('SHAPER_CALIBRATE', None, minval=0, maxval=1)
        time_lapse_camera  = gcmd.get_int('TIME_LAPSE_CAMERA', None, minval=0, maxval=1)
        auto_replenish_filament  = gcmd.get_int('AUTO_REPLENISH_FILAMENT', None, minval=0, maxval=1)
        auto_replenish_ignore_color = gcmd.get_int('REPLENISH_IGNORE_COLOR', None, minval=0, maxval=1)
        filament_entangle_detect = gcmd.get_int('FILAMENT_ENTANGLE_DETECT', None, minval=0, maxval=1)
        filament_entangle_sen = gcmd.get('FILAMENT_ENTANGLE_SEN', None)
        end_led_turn_off = gcmd.get_int('END_LED_TURN_OFF', None, minval=0, maxval=1)
        end_unload_filament = gcmd.get('END_UNLOAD_FILAMENT', None)
        logging.info("[print_task_config] SET_PRINT_PREFERENCES %s", gcmd.get_raw_command_parameters())

        print_stats = self.printer.lookup_object('print_stats', None)
        if print_stats is not None and print_stats.state in ['printing', 'paused']:
            if bed_level is not None or flow_calibrate is not None or shaper_calibrate is not None or \
                    time_lapse_camera is not None or end_unload_filament is not None:
                raise gcmd.error("[print_task_config] not allow to set preferences during printing!")

        if print_stats is not None and print_stats.state in ('printing', 'paused'):
            raise gcmd.error("Task preferences locked during printing")
        tmp_print_task_config = copy.deepcopy(self.print_task_config)
        try:
            if bed_level is not None:
                tmp_print_task_config['auto_bed_leveling'] = bool(bed_level)
                tmp_print_task_config['reprint_info']['auto_bed_leveling'] = bool(bed_level)

            if flow_calibrate is not None:
                tmp_print_task_config['flow_calibrate'] = bool(flow_calibrate)
                tmp_print_task_config['reprint_info']['flow_calibrate'] = bool(flow_calibrate)

            if flow_calibrate_extruders is not None:
                tmp_print_task_config['flow_calib_extruders'] = [True for i in range(PHYSICAL_EXTRUDER_NUM)]
                tmp_print_task_config['reprint_info'].update({'flow_calib_extruders': [True for i in range(PHYSICAL_EXTRUDER_NUM)]})
                calib_extruders = [int(value) for value in flow_calibrate_extruders.split(',')]
                for i in range(PHYSICAL_EXTRUDER_NUM):
                    if i in calib_extruders:
                        tmp_print_task_config['flow_calib_extruders'][i] = True
                        tmp_print_task_config['reprint_info']['flow_calib_extruders'][i] = True
                    else:
                        tmp_print_task_config['flow_calib_extruders'][i] = False
                        tmp_print_task_config['reprint_info']['flow_calib_extruders'][i] = False

            if shaper_calibrate is not None:
                tmp_print_task_config['shaper_calibrate'] = bool(shaper_calibrate)

            if time_lapse_camera is not None:
                tmp_print_task_config['time_lapse_camera'] = bool(time_lapse_camera)
                tmp_print_task_config['reprint_info']['time_lapse_camera'] = bool(time_lapse_camera)

            if auto_replenish_filament is not None:
                tmp_print_task_config['auto_replenish_filament'] = bool(auto_replenish_filament)

            if auto_replenish_ignore_color is not None:
                tmp_print_task_config['replenish_ignore_color'] = bool(auto_replenish_ignore_color)

            if filament_entangle_detect is not None:
                tmp_print_task_config['filament_entangle_detect'] = bool(filament_entangle_detect)

            if filament_entangle_sen is not None:
                if filament_entangle_sen not in [ENTANGLE_SENSITIVITY_HIGH, ENTANGLE_SENSITIVITY_MEDIUM, ENTANGLE_SENSITIVITY_LOW]:
                    raise gcmd.error(f"[print_task_config] filament_entangle_sen error: {filament_entangle_sen}")
                tmp_print_task_config['filament_entangle_sen'] = filament_entangle_sen

            if end_led_turn_off is not None:
                tmp_print_task_config['end_led_turn_off'] = bool(end_led_turn_off)

            if end_unload_filament is not None:
                end_unload_filament_list = None
                try:
                    end_unload_filament_list = self._parse_str_to_list(end_unload_filament)
                except Exception as e:
                    raise gcmd.error("Invalid END_UNLOAD_FILAMENT")

                tmp_print_task_config.update({'end_unload_filament': [False for i in range(PHYSICAL_EXTRUDER_NUM)]})
                tmp_print_task_config['reprint_info'].update({'end_unload_filament': [False for i in range(PHYSICAL_EXTRUDER_NUM)]})

                for i in range(min(len(end_unload_filament_list), PHYSICAL_EXTRUDER_NUM)):
                    if not isinstance(end_unload_filament_list[i], int):
                        raise gcmd.error("[print_task_config] Invalid END_UNLOAD_EXTRUDERS")
                    tmp_print_task_config['end_unload_filament'][i] = bool(end_unload_filament_list[i])
                    tmp_print_task_config['reprint_info']['end_unload_filament'][i] = bool(end_unload_filament_list[i])

            self.print_task_config = tmp_print_task_config


        except Exception as e:
            logging.error("[print_task_config] save print_task_config failed\r\n")
            raise gcmd.error(str(e))


    def _parse_str_to_list(self, param_str):
        result = ast.literal_eval(param_str)
        if isinstance(result, list):
            return result
        else:
            raise ValueError("Not a list")


def load_config(config):
    return PrintTaskConfig(config)
