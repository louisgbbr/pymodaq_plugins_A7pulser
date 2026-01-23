from typing import Union, List
from pymodaq.control_modules.move_utility_classes import DAQ_Move_base, comon_parameters_fun, main, DataActuatorType
from pymodaq.utils.parameter import Parameter
from pymodaq.control_modules.move_utility_classes import DataActuator
import pyvisa

from qtpy.QtCore import Signal
import warnings

warnings.filterwarnings("ignore", category=RuntimeWarning)


# ---------------- Pulser classes -----------------
class A7_pulser_channel:
    def __init__(self, parent, channel):
        self.pulser = parent
        self.index = channel
        self.source_dict = {"OFF": 0, "TRIG": 1, "GATE": 2, "TRIG AND GATE": 3, "INTERNAL": 4}
        self.current_source = 'OFF'
        self.current_divider = 0
        self.current_delay = 0.0
        self.current_width = 0.0

    def set_source(self, source):
        if source not in self.source_dict:
            raise ValueError(f"channel source {source} is not supported")
        addr = 0x0100 + self.index
        self.pulser.write_register(addr, self.source_dict[source])
        self.current_source = source

    def set_divider(self, divider):
        addr = 0x0110 + self.index
        self.pulser.write_register(addr, divider)
        self.current_divider = divider

    def set_delay(self, delay):
        # If delay is callable (method), call it
        if callable(delay):
            delay = delay()
        # If delay is a DataActuator, extract numeric value
        if hasattr(delay, 'value'):
            delay = delay.value

        delayWord = int(delay * 1e9)
        delayWordLSB = delayWord & 0x0000FFFF
        delayWordMSB = (delayWord & 0xFFFF0000) >> 16
        addr_lsb = 0x0120 + self.index
        addr_msb = 0x0130 + self.index
        self.pulser.write_register(addr_lsb, "{:04X}".format(delayWordLSB))
        self.pulser.write_register(addr_msb, "{:04X}".format(delayWordMSB))
        self.current_delay = delay

    def set_width(self, width):
        widthWord = int(width * 1e9)
        widthWordLSB = widthWord & 0x0000FFFF
        widthWordMSB = (widthWord & 0xFFFF0000) >> 16
        addr_lsb = 0x0140 + self.index
        addr_msb = 0x0150 + self.index
        self.pulser.write_register(addr_lsb, "{:04X}".format(widthWordLSB))
        self.pulser.write_register(addr_msb, "{:04X}".format(widthWordMSB))
        self.current_width = width


class A7_pulser:
    def __init__(self, COM_PORT):
        rm = pyvisa.ResourceManager()
        self.rs232 = rm.open_resource(COM_PORT)
        self.rs232.baud_rate = 115200
        self.rs232.read_termination = '\n'
        self.rs232.write_termination = ''
        self.rs232.send_end = False
        self.rs232.query_delay = 0.05
        self.channel = [A7_pulser_channel(self, 3 - i) for i in range(4)]

    def write_register(self, addr, value):
        if type(addr) != str: addr = "{:04X}".format(addr)
        if type(value) != str: value = "{:04X}".format(value)
        self.rs232.query(addr + "g")
        self.rs232.read()
        self.rs232.query(value + "w")
        returnval = self.rs232.read()
        if returnval[:3] != "D:=" or returnval[3:7] != value:
            return -1
        return 0

    def close(self):
        self.rs232.close()


# ---------------- DAQ_Move plugin -----------------
class DAQ_Move_A7_pulser(DAQ_Move_base):
    moving_done = Signal()
    is_multiaxes = True
    _axis_names: Union[List[str], List[int]] = ['A', 'B', 'C', 'D']
    _controller_units: Union[str, List[str]] = 's'
    _epsilon: Union[float, List[float]] = 1e-9
    data_actuator_type = DataActuatorType.DataActuator

    milli = 1e-3
    laser_frequency = 1000
    pulse_period = 1 / laser_frequency

    # Create parameter tree
    params = [{
        'title': 'Move settings', 'name': 'move_settings', 'type': 'group', 'children': []
    }]

    channel_values = {
        'A': {'source': 'TRIG', 'divider': 0, 'delay': 3e-6, 'width': 1e-6},
        'B': {'source': 'TRIG', 'divider': 0, 'delay': 4e-6, 'width': 1e-6},
        'C': {'source': 'TRIG', 'divider': 0, 'delay': 1e-6, 'width': 1e-6},
        'D': {'source': 'TRIG', 'divider': 0, 'delay': 18 * pulse_period / 20, 'width': pulse_period / 20},
    }

    for ch in ['A', 'B', 'C', 'D']:
        vals = channel_values[ch]
        params[0]['children'] += [
            {'title': f'Channel {ch} Source', 'name': f'source_{ch}', 'type': 'list',
             'limits': ['OFF', 'TRIG', 'GATE', 'TRIG AND GATE', 'INTERNAL'], 'value': vals['source']},
            {'title': f'Channel {ch} Divider', 'name': f'divider_{ch}', 'type': 'int',
             'value': vals['divider'], 'min': 0, 'step': 1},
            {'title': f'Channel {ch} Delay [s]', 'name': f'delay_{ch}', 'type': 'float',
             'value': vals['delay'], 'step': 500e-6, 'min': 0, 'scannable': True},
            {'title': f'Channel {ch} Width [s]', 'name': f'width_{ch}', 'type': 'float',
             'value': vals['width'], 'step': 1e-6, 'min': 0},
        ]
    params[0]['children'] += [
        {'title': 'Trigger Update Every N Points', 'name': 'trigger_update_period',
         'type': 'int', 'value': 50, 'min': 1},
    ]
    # Add common axes parameters
    params += comon_parameters_fun(is_multiaxes=True, axis_names=['A', 'B', 'C', 'D'], epsilon=1e-9)

    def ini_attributes(self):
        self.controller: A7_pulser = None
        self.scanned_channel = 'C'  # default scanned channel
        self.global_counter = 0  # initialize counter
        self.config = 1
        self.trigger_update_period = 50

    def ini_stage(self, controller=None):
        self.ini_stage_init(slave_controller=controller)
        from pyvisa import ResourceManager
        rm = ResourceManager()
        ports = rm.list_resources()
        if len(ports) == 0:
            return "No COM port detected", False
        print(ports[0])
        com_port = ports[0]
        try:
            self.controller = A7_pulser(com_port)
            info = f"A7 Pulser initialized on {com_port}"
            initialized = True
        except Exception as e:
            info = str(e)
            initialized = False
        return info, initialized

    def commit_settings(self, param: Parameter):
        if self.controller is None:
            return
        elif param.name() == 'trigger_update_period':
            self.trigger_update_period = param.value()
        for i, ch in enumerate(['A', 'B', 'C', 'D']):
            if param.name() == f'source_{ch}':
                self.controller.channel[i].set_source(param.value())
            elif param.name() == f'divider_{ch}':
                self.controller.channel[i].set_divider(param.value())
            elif param.name() == f'delay_{ch}':
                self.controller.channel[i].set_delay(param.value())
            elif param.name() == f'width_{ch}':
                self.controller.channel[i].set_width(param.value())

    def get_actuator_value(self):
        """Return current value of scanned parameter (e.g., channel C delay)."""
        if self.controller is None:
            return DataActuator(data=0.0)
        # Use the scanned channel (here 'C') to get the current delay
        ch_index = ['A', 'B', 'C', 'D'].index(self.scanned_channel)
        value = self.controller.channel[ch_index].current_delay
        return DataActuator(data=value)

    # Required DAQ_Move_base methods (empty)

    def move_abs(self, value):
        if self.controller is None:
            return
        ch_index = ['A', 'B', 'C', 'D'].index('C')
        if hasattr(value, 'value'):
            value = value.value
        self.controller.channel[ch_index].set_delay(value)

        # Emit move_done_signal with current actuator value
        current = self.controller.channel[ch_index].current_delay
        print(f"[DEBUG] move_abs emitting move_done_signal with value: {current}")

        # 3️⃣ Every N points, update Channel A delay independently
        if self.global_counter % self.trigger_update_period == 0 and self.config == 0:
            self.config = 1
            if self.global_counter == 0:
                new_delay = 3.7e-6
            else:
                new_delay = 503e-6  # 2.0025kHz on AWG is 499.3us so it should be the difference in betweeen the two
            ch_A_index = ['A', 'B', 'C', 'D'].index('A')
            self.controller.channel[ch_A_index].set_delay(new_delay)
            print(f"[GLOBAL COUNTER] Updated Channel A delay to {new_delay:.3e}s "
                  f"at point #{self.global_counter}")
        elif self.global_counter % self.trigger_update_period == 0 and self.config == 1:
            self.config = 0
            ch_A_index = ['A', 'B', 'C', 'D'].index('A')
            new_delay = 3.7e-6
            self.controller.channel[ch_A_index].set_delay(new_delay)
            print(f"[GLOBAL COUNTER] Updated Channel A delay to {new_delay:.3e}s "
                  f"at point #{self.global_counter}")
        else:
            pass
        self.global_counter += 1
        self.move_done_signal.emit(DataActuator(data=current))

    def move_rel(self, value):
        if self.controller is None:
            return
        ch_index = ['A', 'B', 'C', 'D'].index('C')
        current_delay = self.controller.channel[ch_index].current_delay
        new_delay = current_delay + value
        self.controller.channel[ch_index].set_delay(new_delay)

        # Emit move_done_signal with current actuator value
        self.move_done_signal.emit(DataActuator(data=new_delay))
        print(f"[DEBUG] move_rel emitting move_done_signal with value: {new_delay}")

    def move_home(self):
        pass

    def stop_motion(self):
        pass

    def close(self):
        if self.controller is not None:
            self.controller.close()
            self.controller = None


if __name__ == '__main__':
    main(__file__)


