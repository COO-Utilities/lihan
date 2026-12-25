"""Low Level Driver module for Lihan TC4382 Cryocooler"""
import time
import argparse
import sys
from typing import Union
import serial
from serial.tools.list_ports import comports

from hardware_device_base import HardwareSensorBase

REGISTER_ITEMS = {
    # Input registers
    "status_flags":     {"hold_reg": False, "register": 2, "factor": None},
    "mode": {"hold_reg": False, "register": 3, "factor": None},
    "controller_status": {"hold_reg": False, "register": 4, "factor": None},
    "motor_status": {"hold_reg": False, "register": 5, "factor": None},
    "error_code_hi":    {"hold_reg": False, "register": 6, "factor": None},
    "error_code_lo":    {"hold_reg": False, "register": 7, "factor": None},
    "cold_head_status": {"hold_reg": False, "register": 8, "factor": None},
    "cold_head_temp": {"hold_reg": False, "register": 9, "factor": 10.0},
    "output_voltage": {"hold_reg": False, "register": 10, "factor": 10.0},
    "output_current": {"hold_reg": False, "register": 12, "factor": 100.0},
    "output_power": {"hold_reg": False, "register": 13, "factor": 1.0},
    "power_factor": {"hold_reg": False, "register": 14, "factor": 1.0},
    "bus_voltage": {"hold_reg": False, "register": 15, "factor": 10.0},
    "temperature_status": {"hold_reg": False, "register": 16, "factor": None},
    "reject_temp": {"hold_reg": False, "register": 17, "factor": 10.0, "signed": True},
    "motor_temp": {"hold_reg": False, "register": 18, "factor": 10.0, "signed": True},
    "controller_temp": {"hold_reg": False, "register": 19, "factor": 10.0, "signed": True},
    "ambient_temp": {"hold_reg": False, "register": 20, "factor": 10.0, "signed": True},
    "fan_status": {"hold_reg": False, "register": 21, "factor": None},
    "fan_speed_a": {"hold_reg": False, "register": 22, "factor": None},
    "fan_speed_b": {"hold_reg": False, "register": 23, "factor": None},
    "fan_speed_c": {"hold_reg": False, "register": 24, "factor": None},
    "fan_speed_d": {"hold_reg": False, "register": 25, "factor": None},
    "uptime": {"hold_reg": False, "register": 26, "factor": 1.0},
    "total_uptime": {"hold_reg": False, "register": 27, "factor": 1.0},
    # Holding registers
    "setpoint": {"hold_reg": True, "register": 2, "factor": 10.0},
    "set_voltage": {"hold_reg": True, "register": 3, "factor": 10.0},
    "cooling_rate": {"hold_reg": True, "register": 11, "factor": 100.0},
    "comm_address": {"hold_reg": True, "register": 28, "factor": None},
    "comm_baudrate": {"hold_reg": True, "register": 29, "factor": None},
    "configuration": {"hold_reg": True, "register": 30, "factor": None},
    "pid_p": {"hold_reg": True, "register": 32, "factor": 100.0},
    "pid_i": {"hold_reg": True, "register": 33, "factor": 1000.0},
    "pid_d": {"hold_reg": True, "register": 34, "factor": 1000.0},
    "hc_pid_p": {"hold_reg": True, "register": 35, "factor": 100.0},
    "hc_pid_i": {"hold_reg": True, "register": 36, "factor": 1000.0},
    "hc_pid_d": {"hold_reg": True, "register": 37, "factor": 1000.0},
}

def find_port() -> str | None:
    """Find a Tc4382 Cryocooler device."""
    ports = comports()
    for port in ports:
        if port.manufacturer:
            if 'FTDI' in port.manufacturer or 'Silicon Labs' in port.manufacturer:
                return port.device
    return None

def calculate_crc16(data):
    """Calculate Modbus CRC16"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc

class Tc4382(HardwareSensorBase):
    """A driver class for the Lihan TC4382 Cryocooler (Modbus RTU over pyserial)."""
    def __init__(self, log: bool = True, logfile: str = __name__.rsplit(".", 1)[-1],
                 read_timeout: float = 1.0, lock_wait: float = 10.0):
        """Instantiate a Tc4382 driver object."""

        super().__init__(log, logfile)
        self.read_timeout: float = read_timeout
        self.lock_wait: float = lock_wait
        self.ser = None
        self.port:str | None = None
        self.baudrate:int | None = None
        self.configuration: int | None = None

    def connect(self, port: str, baud: int = 4800):  # pylint: disable=W0221
        """Connect to a Tc4382 Cryocooler device.

        The port is opened exclusively. While another process holds it, the
        open is retried for up to lock_wait seconds, then the error is raised.
        """
        self.report_info(f"Connecting to Lihan on {port}...")
        found_port = find_port()
        if port != found_port:
            self.report_warning(f"Lihan port changed from {port} to {found_port}")
        self.port = found_port
        self.baudrate = baud
        deadline = time.monotonic() + self.lock_wait
        while True:
            try:
                self.ser = serial.Serial(port=self.port, baudrate=baud, timeout=self.read_timeout,
                                         exclusive=True)
                break
            except serial.SerialException:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.2)
        time.sleep(1)
        # clear input buffer
        self.ser.reset_input_buffer()
        self.report_info("Lihan connected")
        self._set_connected(True)

    def disconnect(self):
        """Disconnect from a Tc4382 Cryocooler device."""
        if self.ser:
            if self.ser.is_open:
                self.ser.close()
            else:
                self.report_warning("Lihan not connected")
            self.ser = None
            self._set_connected(False)
        else:
            self.report_error("Lihan not connected")
            self._set_connected(False)

    def read_register(self, address, signed=False) -> int | None:
        """Read a single input register"""
        cmd = bytes([0x01, 0x04, 0x00, address, 0x00, 0x01])
        crc = calculate_crc16(cmd)
        cmd += crc.to_bytes(2, 'little')

        self.ser.reset_input_buffer()
        self.ser.write(cmd)
        time.sleep(0.1)

        response = self.ser.read(7)
        if len(response) != 7:
            self.report_error(f"read_register {address}: short response: {response!r}")
            return None
        if response[0] != 0x01 or response[1] != 0x04 or response[2] != 0x02:
            self.report_error(f"read_register {address}: bad header: {response!r}")
            return None
        if calculate_crc16(response[:5]) != int.from_bytes(response[5:7], 'little'):
            self.report_error(f"read_register {address}: CRC mismatch: {response!r}")
            return None
        return int.from_bytes(response[3:5], byteorder='big', signed=signed)

    def read_holding_register(self, address) -> int | None:
        """Read a single holding register (for setpoints)"""
        cmd = bytes([0x01, 0x03, 0x00, address, 0x00, 0x01])
        crc = calculate_crc16(cmd)
        cmd += crc.to_bytes(2, 'little')

        self.ser.reset_input_buffer()
        self.ser.write(cmd)
        time.sleep(0.1)

        response = self.ser.read(7)
        if len(response) != 7:
            self.report_error(f"read_holding_register {address}: short response: {response!r}")
            return None
        if response[0] != 0x01 or response[1] != 0x03 or response[2] != 0x02:
            self.report_error(f"read_holding_register {address}: bad header: {response!r}")
            return None
        if calculate_crc16(response[:5]) != int.from_bytes(response[5:7], 'little'):
            self.report_error(f"read_holding_register {address}: CRC mismatch: {response!r}")
            return None
        return int.from_bytes(response[3:5], byteorder='big')

    def write_holding_register(self, address, value) -> bool:
        """Write single holding register"""
        cmd = bytes([0x01, 0x06]) + address.to_bytes(2, 'big') + value.to_bytes(2, 'big')
        crc = calculate_crc16(cmd)
        cmd += crc.to_bytes(2, 'little')
        self.report_debug(f"write_holding_register: sending: {cmd}")

        self.ser.reset_input_buffer()
        time.sleep(0.1)
        write_response = self.ser.write(cmd)
        self.report_debug(f"write_holding_register: write response: {write_response}")
        time.sleep(0.5)

        response = self.ser.read(100)
        self.report_debug(f"write_holding_register: read response: {response}")
        return len(response) > 0

    def fault_clear(self) -> bool:
        """Clear a fault"""
        cmd = bytes.fromhex('01050030FF008C35')
        write_response = self.ser.write(cmd)
        self.report_debug(f"fault_clear: write response: {write_response}")
        time.sleep(0.5)

        response = self.ser.read(100)
        self.report_debug(f"fault_clear: read response: {response}")
        return len(response) > 0

    def start(self) -> bool:
        """Start the cryocooler"""
        cmd = bytes.fromhex('01050020FF008DF0')
        write_response = self.ser.write(cmd)
        self.report_debug(f"start: write response: {write_response}")
        time.sleep(0.5)

        response = self.ser.read(100)
        self.report_debug(f"start: read response: {response}")
        return len(response) > 0

    def stop(self) -> bool:
        """Stop the cryocooler"""
        cmd = bytes.fromhex('010500200000CC00')
        write_response = self.ser.write(cmd)
        self.report_debug(f"stop: write response: {write_response}")
        time.sleep(0.5)

        response = self.ser.read(100)
        self.report_debug(f"stop: read response: {response}")
        return len(response) > 0

    def _current_configuration(self) -> int | None:
        """Return the cached configuration, reading it from the device if needed."""
        if self.configuration is None:
            self.get_device_configuration()
        if self.configuration is None:
            self.report_error("Unable to read device configuration")
        return self.configuration

    def set_power_mode(self) -> bool:
        """Set power mode (clear the Temp PID enable bit, preserving other bits)"""
        config = self._current_configuration()
        if config is None:
            return False
        return self.set_configuration(config & ~1)

    def set_temperature_mode(self) -> bool:
        """Set temperature mode (set the Temp PID enable bit, preserving other bits)"""
        config = self._current_configuration()
        if config is None:
            return False
        return self.set_configuration(config | 1)

    def set_configuration(self, new_config: int) -> bool:
        """Set configuration"""
        write_response = self.write_holding_register(30, new_config)
        self.report_debug(f"set_configuration: write response: {write_response}")
        time.sleep(0.5)

        response = self.ser.read(100)
        self.report_debug(f"set_configuration: read response: {response}")
        self.get_device_configuration()
        return len(response) > 0

    def set_temperature(self, temp_k: float) -> bool:
        """Set target temperature in Kelvin"""
        # temp_raw = int(temp_k * 10.0)  # this should work, but is too large by 10 times
        temp_raw = int(temp_k)
        return self.write_holding_register(2, temp_raw)

    def set_voltage(self, voltage: float) -> bool:
        """Set target voltage in volts"""
        voltage_raw = int(voltage * 10.0)
        return self.write_holding_register(3, voltage_raw)

    def get_coldhead_temp(self) -> float | None:
        """Get coldhead temperature in Kelvin"""
        temp_raw = self.read_register(9)
        self.report_debug(f"get_coldhead_temp raw value: {temp_raw}")
        if temp_raw is not None:
            return temp_raw / 10.0
        return None

    def get_setpoint(self):
        """Get temperature setpoint in Kelvin"""
        setpoint_raw = self.read_holding_register(2)
        self.report_debug(f"get_setpoint raw value: {setpoint_raw}")
        if setpoint_raw is not None:
            return setpoint_raw / 10.0
        return None

    def get_set_voltage(self):
        """Get voltage setpoint"""
        voltage_raw = self.read_holding_register(3)
        self.report_debug(f"get_set_voltage raw value: {voltage_raw}")
        if voltage_raw is not None:
            return voltage_raw / 10.0
        return None

    def get_error_code(self) -> int | None:
        """Read the 32-bit error code from input registers 6 and 7.

        Two single-register reads: this firmware answers multi-register
        requests (per protocol doc R3.1 sec. 5) with a single register,
        so an atomic two-register read is not possible.
        """
        hi = self.read_register(6)
        if hi is None:
            return None
        lo = self.read_register(7)
        if lo is None:
            return None
        return (hi << 16) | lo

    def get_device_status(self):
        """Get controller status"""
        status = self.read_register(2)
        self.report_debug(f"status raw: {status}")
        stat = []
        stat_no = 0
        if status is not None:
            # bit 0
            if status & (1 << 0) != 0:
                stat.append("Running")
            if status & (1 << 1) != 0:
                stat.append("Fault")
            if status & (1 << 2) != 0:
                stat.append("Control stability")
            if status & (1 << 3) != 0:
                stat.append("Power off")
            if "Fault" in stat or "Control stability" in stat or "Power off" in stat:
                stat_no = -1
            if stat:
                stat_str = ",".join(stat)
                self._set_status((stat_no, stat_str))
                return stat_str
            return None
        return None

    def get_device_configuration(self):
        """Get controller configuration"""
        config = self.read_holding_register(30)
        self.report_debug(f"config raw: {config}")
        conf = []
        if config is not None:
            self.configuration = config
            # bit 0
            if config & (1 << 0) != 0:
                conf.append("Temp PID enable")
            if config & (1 << 1) != 0:
                conf.append("Temp cooling rate control")
            if config & (1 << 2) != 0:
                conf.append("Htr compensation")
            if config & (1 << 3) != 0:
                conf.append("Rej/Motor temp detect")
            if config & (1 << 4) != 0:
                conf.append("Power On recovery")
            if config & (1 << 5) != 0:
                conf.append("Power On autostart")
            if config & (1 << 6) != 0:
                conf.append("Pressure PID control")
            if config & (1 << 7) != 0:
                conf.append("Overtemp reduction")
            if conf:
                conf_str = ",".join(conf)
                return conf_str
            return None
        return None

    def _send_command(self, *args, **kwargs):
        """Send a command to the Tc4382 Cryocooler device."""
        self.report_warning("Not implemented")

    def _read_reply(self) -> Union[str, None]:
        """Read a reply from the Tc4382 Cryocooler device."""
        self.report_warning("Not implemented")

    # pylint: disable=too-many-branches
    def get_atomic_value(self, item: str ="") -> Union[float, int, str, None]:
        """Read a value from the Tc4382 Cryocooler device."""
        self.report_debug(f"Geting {item}")
        retval = None
        if "help" in item:
            print("Available items:\n")
            for its in REGISTER_ITEMS:
                print(its)
            print("error_code")
            return retval
        if "configuration" in item:
            retval = self.get_device_configuration()
        elif item == "error_code":
            retval = self.get_error_code()
        elif item in REGISTER_ITEMS:
            reg = REGISTER_ITEMS[item]["register"]
            hreg = REGISTER_ITEMS[item]["hold_reg"]
            factor = REGISTER_ITEMS[item]["factor"]
            if hreg:
                retval = self.read_holding_register(reg)
            else:
                retval = self.read_register(reg, signed=REGISTER_ITEMS[item].get("signed", False))
            if retval is not None:
                if factor is not None:
                    retval = retval / factor
        else:
            self.report_warning(f"Not a legal item: {item}")
        return retval

# pylint: disable=too-many-branches
def main():
    """CLI for the Lihan TC4382 Cryocooler device."""

    parser = argparse.ArgumentParser(
        description="Lihan TC4382 Cryocooler CLI.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
    Examples:
        lihan get cold_head_temp
        lihan set 77
        lihan start
        lihan stop
        lihan clear
        """)

    parser.add_argument("action", choices=["get", "set", "start", "stop", "clear"],
                        help="Action to perform")
    parser.add_argument("param", nargs='?',
                        help="Parameter (e.g., 'output_power' for get, or '77' for set)")
    parser.add_argument("--port", help="Tc4382 serial port (e.g. /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=4800, help="Baud rate (default: 4800)")

    if len(sys.argv) == 1:
        parser.print_help()
        sys.exit(0)

    args = parser.parse_args()

    target_port = args.port if args.port else find_port()
    if not target_port:
        print("Error: Device not found.  Please connect the device or specify --port.")
        sys.exit(1)

    lihan = Tc4382(log=False)

    try:
        lihan.connect(target_port, args.baud)

        if args.action == "get":
            if not args.param:
                print("Error: 'get' requires a parameter.")
                print("Type 'lihan get help' for a list of valid parameters.")
            else:
                result = lihan.get_atomic_value(args.param)
                if result is not None:
                    print(result)
        elif args.action == "set":
            if not args.param:
                print("Error: 'set' requires a temperature value (e.g., set 77).")
            else:
                success = lihan.set_temperature(float(args.param))
                print(f"Set temperature to {args.param}K: {'SUCCESS' if success else 'FAILED'}")
        elif args.action == "start":
            success = lihan.start()
            print(f"Cryocooler start: {'SUCCESS' if success else 'FAILED'}")
        elif args.action == "stop":
            success = lihan.stop()
            print(f"Cryocooler stop: {'SUCCESS' if success else 'FAILED'}")
        elif args.action == "clear":
            success = lihan.fault_clear()
            print(f"Cryocooler fault_clear: {'SUCCESS' if success else 'FAILED'}")
    # pylint: disable=broad-except
    except Exception as e:
        print(f"Cryocooler error: {e}")
    finally:
        if lihan.is_connected():
            lihan.disconnect()

if __name__ == "__main__":
    main()
