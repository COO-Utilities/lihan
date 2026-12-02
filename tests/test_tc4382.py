"""Unit tests for the Lihan TC4382 cryocooler driver (tc4382 module)."""
import sys
import unittest
from unittest.mock import MagicMock, patch
from types import SimpleNamespace

# pylint: disable=import-error,no-name-in-module
import tc4382
from tc4382 import Tc4382, calculate_crc16, find_port, REGISTER_ITEMS


def modbus_read_response(func: int, value: int, signed: bool = False) -> bytes:
    """Build a valid 7-byte Modbus RTU read response for a single register."""
    body = bytes([0x01, func, 0x02]) + value.to_bytes(2, "big", signed=signed)
    return body + calculate_crc16(body).to_bytes(2, "little")


def input_response(value: int, signed: bool = False) -> bytes:
    """Valid response to a read-input-register (0x04) request."""
    return modbus_read_response(0x04, value, signed)


def holding_response(value: int) -> bytes:
    """Valid response to a read-holding-register (0x03) request."""
    return modbus_read_response(0x03, value)


def with_crc(cmd: bytes) -> bytes:
    """Append a little-endian Modbus CRC to cmd."""
    return cmd + calculate_crc16(cmd).to_bytes(2, "little")


class TestCrc16(unittest.TestCase):
    """Tests for the Modbus CRC16 helper."""

    def test_known_vector(self):
        """Standard Modbus example: 01 03 00 00 00 01 -> CRC 0x0A84 (84 0A on the wire)."""
        self.assertEqual(calculate_crc16(bytes.fromhex("010300000001")), 0x0A84)

    def test_empty(self):
        """CRC of no data is the initial value."""
        self.assertEqual(calculate_crc16(b""), 0xFFFF)

    def test_hardcoded_coil_commands_have_valid_crc(self):
        """The hard-coded start/stop/fault-clear frames must carry correct CRCs."""
        for frame in ("01050020FF008DF0", "010500200000CC00", "01050030FF008C35"):
            raw = bytes.fromhex(frame)
            with self.subTest(frame=frame):
                self.assertEqual(calculate_crc16(raw[:-2]),
                                 int.from_bytes(raw[-2:], "little"))


class TestFindPort(unittest.TestCase):
    """Tests for serial port auto-detection."""

    @patch("tc4382.comports")
    def test_ftdi(self, mock_comports):
        """An FTDI adapter is detected."""
        mock_comports.return_value = [
            SimpleNamespace(manufacturer=None, device="/dev/ttyS0"),
            SimpleNamespace(manufacturer="FTDI", device="/dev/ttyUSB0"),
        ]
        self.assertEqual(find_port(), "/dev/ttyUSB0")

    @patch("tc4382.comports")
    def test_silicon_labs(self, mock_comports):
        """A Silicon Labs adapter is detected."""
        mock_comports.return_value = [
            SimpleNamespace(manufacturer="Silicon Labs", device="/dev/ttyUSB1"),
        ]
        self.assertEqual(find_port(), "/dev/ttyUSB1")

    @patch("tc4382.comports")
    def test_no_match(self, mock_comports):
        """Returns None when no known adapter is present."""
        mock_comports.return_value = [
            SimpleNamespace(manufacturer="Acme", device="/dev/ttyACM0"),
            SimpleNamespace(manufacturer=None, device="/dev/ttyS0"),
        ]
        self.assertIsNone(find_port())

    @patch("tc4382.comports", return_value=[])
    def test_no_ports(self, _mock_comports):
        """Returns None when there are no ports."""
        self.assertIsNone(find_port())


class Tc4382TestCase(unittest.TestCase):
    """Base fixture: a Tc4382 with a mocked, already-open serial port."""

    def setUp(self):
        sleep_patcher = patch("tc4382.time.sleep")
        self.mock_sleep = sleep_patcher.start()
        self.addCleanup(sleep_patcher.stop)

        self.controller = Tc4382(log=False)
        self.ser = MagicMock()
        self.ser.is_open = True
        self.ser.read.return_value = b""
        self.controller.ser = self.ser
        self.controller._set_connected(True)  # pylint: disable=protected-access


class TestConnection(unittest.TestCase):
    """Tests for connect/disconnect."""

    def setUp(self):
        sleep_patcher = patch("tc4382.time.sleep")
        sleep_patcher.start()
        self.addCleanup(sleep_patcher.stop)
        self.controller = Tc4382(log=False)

    @patch("tc4382.find_port", return_value="/dev/ttyUSB0")
    @patch("tc4382.serial.Serial")
    def test_connect(self, mock_serial, _mock_find):
        """connect opens the serial port and marks the device connected."""
        self.controller.connect("/dev/ttyUSB0", 9600)
        mock_serial.assert_called_once_with(port="/dev/ttyUSB0", baudrate=9600,
                                            timeout=1.0, exclusive=True)
        mock_serial.return_value.reset_input_buffer.assert_called_once()
        self.assertTrue(self.controller.is_connected())
        self.assertEqual(self.controller.port, "/dev/ttyUSB0")
        self.assertEqual(self.controller.baudrate, 9600)
        self.assertIs(self.controller.ser, mock_serial.return_value)

    @patch("tc4382.find_port", return_value="/dev/ttyUSB0")
    @patch("tc4382.serial.Serial")
    def test_connect_default_baud(self, mock_serial, _mock_find):
        """Default baud rate is 4800."""
        self.controller.connect("/dev/ttyUSB0")
        self.assertEqual(mock_serial.call_args.kwargs["baudrate"], 4800)

    @patch("tc4382.serial.Serial")
    def test_connect_custom_timeout(self, mock_serial):
        """read_timeout from the constructor is passed to the serial port."""
        controller = Tc4382(log=False, read_timeout=2.5)
        with patch("tc4382.find_port", return_value="/dev/ttyUSB0"):
            controller.connect("/dev/ttyUSB0")
        self.assertEqual(mock_serial.call_args.kwargs["timeout"], 2.5)

    @patch("tc4382.find_port", return_value="/dev/ttyUSB3")
    @patch("tc4382.serial.Serial")
    def test_connect_port_changed(self, mock_serial, _mock_find):
        """If the detected port differs, it is used and a warning reported."""
        with patch.object(self.controller, "report_warning") as mock_warn:
            self.controller.connect("/dev/ttyUSB0")
        mock_warn.assert_called_once()
        self.assertEqual(self.controller.port, "/dev/ttyUSB3")
        self.assertEqual(mock_serial.call_args.kwargs["port"], "/dev/ttyUSB3")

    def test_disconnect_open(self):
        """disconnect closes an open port."""
        ser = MagicMock(is_open=True)
        self.controller.ser = ser
        self.controller._set_connected(True)  # pylint: disable=protected-access
        self.controller.disconnect()
        ser.close.assert_called_once()
        self.assertIsNone(self.controller.ser)
        self.assertFalse(self.controller.is_connected())

    def test_disconnect_already_closed(self):
        """disconnect on a closed port warns and does not call close."""
        ser = MagicMock(is_open=False)
        self.controller.ser = ser
        with patch.object(self.controller, "report_warning") as mock_warn:
            self.controller.disconnect()
        ser.close.assert_not_called()
        mock_warn.assert_called_once()
        self.assertIsNone(self.controller.ser)
        self.assertFalse(self.controller.is_connected())

    def test_disconnect_never_connected(self):
        """disconnect without a serial object reports an error."""
        with patch.object(self.controller, "report_error") as mock_err:
            self.controller.disconnect()
        mock_err.assert_called_once()
        self.assertFalse(self.controller.is_connected())


class TestReadRegister(Tc4382TestCase):
    """Tests for read_register (Modbus function 0x04)."""

    def test_request_frame(self):
        """The request frame is correct and the input buffer is flushed first."""
        self.ser.read.return_value = input_response(0)
        self.controller.read_register(9)
        self.ser.reset_input_buffer.assert_called_once()
        self.ser.write.assert_called_once_with(with_crc(bytes([1, 4, 0, 9, 0, 1])))
        self.ser.read.assert_called_once_with(7)

    def test_value(self):
        """A valid response is decoded big-endian."""
        self.ser.read.return_value = input_response(0x1234)
        self.assertEqual(self.controller.read_register(9), 0x1234)

    def test_unsigned_default(self):
        """Values >= 0x8000 are unsigned by default."""
        self.ser.read.return_value = input_response(0xFFF6)
        self.assertEqual(self.controller.read_register(17), 0xFFF6)

    def test_signed(self):
        """signed=True decodes two's complement."""
        self.ser.read.return_value = input_response(-10, signed=True)
        self.assertEqual(self.controller.read_register(17, signed=True), -10)

    def test_short_response(self):
        """A short response returns None and reports an error."""
        self.ser.read.return_value = input_response(5)[:5]
        with patch.object(self.controller, "report_error") as mock_err:
            self.assertIsNone(self.controller.read_register(9))
        mock_err.assert_called_once()

    def test_empty_response(self):
        """No response returns None."""
        self.ser.read.return_value = b""
        self.assertIsNone(self.controller.read_register(9))

    def test_bad_function_code(self):
        """A holding-register response to an input read is rejected."""
        self.ser.read.return_value = holding_response(5)
        self.assertIsNone(self.controller.read_register(9))

    def test_bad_slave_address(self):
        """A response from the wrong slave address is rejected."""
        body = bytes([0x02, 0x04, 0x02, 0x00, 0x05])
        self.ser.read.return_value = body + calculate_crc16(body).to_bytes(2, "little")
        self.assertIsNone(self.controller.read_register(9))

    def test_bad_byte_count(self):
        """A response with the wrong byte count is rejected."""
        body = bytes([0x01, 0x04, 0x04, 0x00, 0x05])
        self.ser.read.return_value = body + calculate_crc16(body).to_bytes(2, "little")
        self.assertIsNone(self.controller.read_register(9))

    def test_crc_mismatch(self):
        """A corrupted CRC is rejected."""
        resp = bytearray(input_response(5))
        resp[-1] ^= 0xFF
        self.ser.read.return_value = bytes(resp)
        with patch.object(self.controller, "report_error") as mock_err:
            self.assertIsNone(self.controller.read_register(9))
        self.assertIn("CRC", mock_err.call_args.args[0])


class TestReadHoldingRegister(Tc4382TestCase):
    """Tests for read_holding_register (Modbus function 0x03)."""

    def test_request_frame(self):
        """The request frame is correct."""
        self.ser.read.return_value = holding_response(0)
        self.controller.read_holding_register(30)
        self.ser.reset_input_buffer.assert_called_once()
        self.ser.write.assert_called_once_with(with_crc(bytes([1, 3, 0, 30, 0, 1])))
        self.ser.read.assert_called_once_with(7)

    def test_value(self):
        """A valid response is decoded."""
        self.ser.read.return_value = holding_response(770)
        self.assertEqual(self.controller.read_holding_register(2), 770)

    def test_short_response(self):
        """A short response returns None."""
        self.ser.read.return_value = b"\x01\x03"
        self.assertIsNone(self.controller.read_holding_register(2))

    def test_bad_function_code(self):
        """An input-register response to a holding read is rejected."""
        self.ser.read.return_value = input_response(770)
        self.assertIsNone(self.controller.read_holding_register(2))

    def test_crc_mismatch(self):
        """A corrupted CRC is rejected."""
        resp = bytearray(holding_response(770))
        resp[3] ^= 0x01
        self.ser.read.return_value = bytes(resp)
        self.assertIsNone(self.controller.read_holding_register(2))


class TestWriteCommands(Tc4382TestCase):
    """Tests for register writes and coil commands."""

    def test_write_holding_register_frame(self):
        """write_holding_register sends a function-0x06 frame with CRC."""
        self.ser.read.return_value = b"\x01\x06"
        self.assertTrue(self.controller.write_holding_register(2, 0x0302))
        self.ser.write.assert_called_once_with(
            with_crc(bytes([0x01, 0x06, 0x00, 0x02, 0x03, 0x02])))
        self.ser.reset_input_buffer.assert_called_once()

    def test_write_holding_register_no_reply(self):
        """No reply means failure."""
        self.ser.read.return_value = b""
        self.assertFalse(self.controller.write_holding_register(2, 77))

    def test_write_holding_register_large_address(self):
        """Addresses above 255 are encoded in two bytes."""
        self.ser.read.return_value = b"x"
        self.controller.write_holding_register(0x0102, 1)
        self.assertEqual(self.ser.write.call_args.args[0][2:4], b"\x01\x02")

    def test_coil_commands(self):
        """start/stop/fault_clear send their fixed frames and report success."""
        cases = {
            "start": "01050020FF008DF0",
            "stop": "010500200000CC00",
            "fault_clear": "01050030FF008C35",
        }
        for method, frame in cases.items():
            with self.subTest(method=method):
                self.ser.reset_mock()
                self.ser.read.return_value = bytes.fromhex(frame)
                self.assertTrue(getattr(self.controller, method)())
                self.ser.write.assert_called_once_with(bytes.fromhex(frame))

    def test_coil_commands_no_reply(self):
        """start/stop/fault_clear return False with no reply."""
        self.ser.read.return_value = b""
        for method in ("start", "stop", "fault_clear"):
            with self.subTest(method=method):
                self.assertFalse(getattr(self.controller, method)())

    def test_set_temperature(self):
        """set_temperature writes holding register 2."""
        with patch.object(self.controller, "write_holding_register",
                          return_value=True) as mock_write:
            self.assertTrue(self.controller.set_temperature(77.0))
        mock_write.assert_called_once()
        self.assertEqual(mock_write.call_args.args[0], 2)
        self.assertIsInstance(mock_write.call_args.args[1], int)

    def test_set_voltage(self):
        """set_voltage writes holding register 3 scaled by 10."""
        with patch.object(self.controller, "write_holding_register",
                          return_value=True) as mock_write:
            self.assertTrue(self.controller.set_voltage(12.5))
        mock_write.assert_called_once_with(3, 125)

    def test_set_configuration(self):
        """set_configuration writes register 30 and refreshes the config."""
        self.ser.read.return_value = b"ack"
        with patch.object(self.controller, "write_holding_register",
                          return_value=True) as mock_write, \
                patch.object(self.controller, "get_device_configuration") as mock_get:
            self.assertTrue(self.controller.set_configuration(0x11))
        mock_write.assert_called_once_with(30, 0x11)
        mock_get.assert_called_once()

    def test_set_configuration_no_reply(self):
        """set_configuration returns False with no reply."""
        self.ser.read.return_value = b""
        with patch.object(self.controller, "write_holding_register", return_value=True), \
                patch.object(self.controller, "get_device_configuration"):
            self.assertFalse(self.controller.set_configuration(0x11))


class TestModeSwitching(Tc4382TestCase):
    """Tests for set_power_mode / set_temperature_mode bit handling."""

    def _run(self, method, cached, read_value=None):
        """Call method with a cached config; return the value written (or None)."""
        self.controller.configuration = cached

        def fake_read():
            self.controller.configuration = read_value

        with patch.object(self.controller, "get_device_configuration",
                          side_effect=fake_read) as mock_read, \
                patch.object(self.controller, "set_configuration",
                             return_value=True) as mock_set:
            result = getattr(self.controller, method)()
        written = mock_set.call_args.args[0] if mock_set.called else None
        return result, written, mock_read

    def test_power_mode_clears_bit0_only(self):
        """Power mode clears Temp PID enable and preserves other bits."""
        result, written, _ = self._run("set_power_mode", 0b10110101)
        self.assertTrue(result)
        self.assertEqual(written, 0b10110100)

    def test_power_mode_already_set(self):
        """Power mode is idempotent."""
        _, written, _ = self._run("set_power_mode", 0b00110000)
        self.assertEqual(written, 0b00110000)

    def test_temperature_mode_sets_bit0_only(self):
        """Temperature mode sets Temp PID enable and preserves other bits."""
        result, written, _ = self._run("set_temperature_mode", 0b10110100)
        self.assertTrue(result)
        self.assertEqual(written, 0b10110101)

    def test_temperature_mode_already_set(self):
        """Temperature mode is idempotent."""
        _, written, _ = self._run("set_temperature_mode", 0b00000011)
        self.assertEqual(written, 0b00000011)

    def test_cached_config_not_reread(self):
        """A cached configuration is used without reading the device."""
        _, _, mock_read = self._run("set_temperature_mode", 0)
        mock_read.assert_not_called()

    def test_uncached_config_is_read(self):
        """With no cached configuration, it is read from the device first."""
        for method, device_value, expected in (("set_power_mode", 0x11, 0x10),
                                               ("set_temperature_mode", 0x10, 0x11)):
            with self.subTest(method=method):
                result, written, mock_read = self._run(method, None, read_value=device_value)
                mock_read.assert_called_once()
                self.assertTrue(result)
                self.assertEqual(written, expected)

    def test_unreadable_config_fails(self):
        """If the configuration can't be read, nothing is written and False returned."""
        for method in ("set_power_mode", "set_temperature_mode"):
            with self.subTest(method=method), \
                    patch.object(self.controller, "report_error") as mock_err:
                result, written, _ = self._run(method, None, read_value=None)
                self.assertFalse(result)
                self.assertIsNone(written)
                mock_err.assert_called_once()


class TestGetters(Tc4382TestCase):
    """Tests for the scaled value getters."""

    def test_get_coldhead_temp(self):
        """Cold head temperature is register 9 / 10."""
        with patch.object(self.controller, "read_register", return_value=773) as mock_read:
            self.assertAlmostEqual(self.controller.get_coldhead_temp(), 77.3)
        mock_read.assert_called_once_with(9)

    def test_get_coldhead_temp_failure(self):
        """A failed read yields None."""
        with patch.object(self.controller, "read_register", return_value=None):
            self.assertIsNone(self.controller.get_coldhead_temp())

    def test_get_setpoint(self):
        """Setpoint is holding register 2 / 10."""
        with patch.object(self.controller, "read_holding_register",
                          return_value=800) as mock_read:
            self.assertAlmostEqual(self.controller.get_setpoint(), 80.0)
        mock_read.assert_called_once_with(2)

    def test_get_setpoint_failure(self):
        """A failed read yields None."""
        with patch.object(self.controller, "read_holding_register", return_value=None):
            self.assertIsNone(self.controller.get_setpoint())

    def test_get_set_voltage(self):
        """Voltage setpoint is holding register 3 / 10."""
        with patch.object(self.controller, "read_holding_register",
                          return_value=240) as mock_read:
            self.assertAlmostEqual(self.controller.get_set_voltage(), 24.0)
        mock_read.assert_called_once_with(3)

    def test_get_set_voltage_failure(self):
        """A failed read yields None."""
        with patch.object(self.controller, "read_holding_register", return_value=None):
            self.assertIsNone(self.controller.get_set_voltage())

    def test_zero_readings_are_not_none(self):
        """A raw reading of 0 is returned as 0.0, not treated as a failure."""
        with patch.object(self.controller, "read_register", return_value=0):
            self.assertEqual(self.controller.get_coldhead_temp(), 0.0)
        with patch.object(self.controller, "read_holding_register", return_value=0):
            self.assertEqual(self.controller.get_setpoint(), 0.0)
            self.assertEqual(self.controller.get_set_voltage(), 0.0)

    def test_get_error_code(self):
        """Error code combines registers 6 (high) and 7 (low)."""
        with patch.object(self.controller, "read_register",
                          side_effect=[0x0001, 0x0203]) as mock_read:
            self.assertEqual(self.controller.get_error_code(), 0x00010203)
        self.assertEqual([c.args[0] for c in mock_read.call_args_list], [6, 7])

    def test_get_error_code_hi_fails(self):
        """A failed high-word read yields None without reading the low word."""
        with patch.object(self.controller, "read_register",
                          side_effect=[None]) as mock_read:
            self.assertIsNone(self.controller.get_error_code())
        mock_read.assert_called_once_with(6)

    def test_get_error_code_lo_fails(self):
        """A failed low-word read yields None."""
        with patch.object(self.controller, "read_register", side_effect=[1, None]):
            self.assertIsNone(self.controller.get_error_code())

    def test_end_to_end_coldhead_over_serial(self):
        """Cold head temperature decoded from a real Modbus frame."""
        self.ser.read.return_value = input_response(1234)
        self.assertAlmostEqual(self.controller.get_coldhead_temp(), 123.4)


class TestDeviceStatus(Tc4382TestCase):
    """Tests for get_device_status bit decoding."""

    def _status(self, raw):
        with patch.object(self.controller, "read_register", return_value=raw):
            return self.controller.get_device_status()

    def test_running(self):
        """Running alone is a healthy status."""
        self.assertEqual(self._status(0b0001), "Running")
        self.assertEqual(self.controller.get_status()[0], 0)

    def test_fault(self):
        """Fault sets a negative status number."""
        self.assertEqual(self._status(0b0011), "Running,Fault")
        self.assertEqual(self.controller.get_status(), (-1, "Running,Fault"))

    def test_all_bits(self):
        """All defined bits are decoded in order."""
        self.assertEqual(self._status(0b1111),
                         "Running,Fault,Control stability,Power off")
        self.assertEqual(self.controller.get_status()[0], -1)

    def test_power_off(self):
        """Power off alone is flagged as not OK."""
        self.assertEqual(self._status(0b1000), "Power off")
        self.assertEqual(self.controller.get_status()[0], -1)

    def test_no_bits(self):
        """No flags set yields None."""
        self.assertIsNone(self._status(0))

    def test_read_failure(self):
        """A failed read yields None."""
        self.assertIsNone(self._status(None))

    def test_reads_register_2(self):
        """Status comes from input register 2."""
        with patch.object(self.controller, "read_register", return_value=1) as mock_read:
            self.controller.get_device_status()
        mock_read.assert_called_once_with(2)


class TestDeviceConfiguration(Tc4382TestCase):
    """Tests for get_device_configuration bit decoding."""

    def _config(self, raw):
        with patch.object(self.controller, "read_holding_register",
                          return_value=raw) as mock_read:
            result = self.controller.get_device_configuration()
        mock_read.assert_called_once_with(30)
        return result

    def test_single_bit(self):
        """Bit 0 is Temp PID enable, and the raw value is cached."""
        self.assertEqual(self._config(0x01), "Temp PID enable")
        self.assertEqual(self.controller.configuration, 0x01)

    def test_all_bits(self):
        """All eight defined bits decode in order."""
        self.assertEqual(self._config(0xFF), ",".join([
            "Temp PID enable", "Temp cooling rate control", "Htr compensation",
            "Rej/Motor temp detect", "Power On recovery", "Power On autostart",
            "Pressure PID control", "Overtemp reduction"]))

    def test_mixed_bits(self):
        """Non-contiguous bits decode correctly."""
        self.assertEqual(self._config(0b00100100), "Htr compensation,Power On autostart")

    def test_zero(self):
        """No bits set yields None but still caches the value."""
        self.assertIsNone(self._config(0))
        self.assertEqual(self.controller.configuration, 0)

    def test_read_failure(self):
        """A failed read yields None and leaves the cache unchanged."""
        self.controller.configuration = 5
        self.assertIsNone(self._config(None))
        self.assertEqual(self.controller.configuration, 5)


class TestGetAtomicValue(Tc4382TestCase):
    """Tests for get_atomic_value item dispatch."""

    def test_every_input_register_item(self):
        """Each input-register item reads the right register with the right scaling."""
        for item, spec in REGISTER_ITEMS.items():
            if spec["hold_reg"] or item == "configuration":
                continue
            with self.subTest(item=item), \
                    patch.object(self.controller, "read_register",
                                 return_value=500) as mock_read:
                value = self.controller.get_atomic_value(item)
                mock_read.assert_called_once_with(spec["register"],
                                                  signed=spec.get("signed", False))
                expected = 500 if spec["factor"] is None else 500 / spec["factor"]
                self.assertEqual(value, expected)

    def test_every_holding_register_item(self):
        """Each holding-register item reads the right register with the right scaling."""
        for item, spec in REGISTER_ITEMS.items():
            if not spec["hold_reg"] or item == "configuration":
                continue
            with self.subTest(item=item), \
                    patch.object(self.controller, "read_holding_register",
                                 return_value=500) as mock_read:
                value = self.controller.get_atomic_value(item)
                mock_read.assert_called_once_with(spec["register"])
                expected = 500 if spec["factor"] is None else 500 / spec["factor"]
                self.assertEqual(value, expected)

    def test_signed_temperature_over_serial(self):
        """A negative reject temperature is decoded from a real frame."""
        self.ser.read.return_value = input_response(-52, signed=True)
        self.assertAlmostEqual(self.controller.get_atomic_value("reject_temp"), -5.2)

    def test_scaled_zero_is_returned(self):
        """A zero reading is returned as 0.0, not None."""
        with patch.object(self.controller, "read_register", return_value=0):
            self.assertEqual(self.controller.get_atomic_value("output_power"), 0.0)

    def test_read_failure(self):
        """A failed read yields None."""
        with patch.object(self.controller, "read_register", return_value=None):
            self.assertIsNone(self.controller.get_atomic_value("cold_head_temp"))

    def test_configuration(self):
        """'configuration' dispatches to get_device_configuration."""
        with patch.object(self.controller, "get_device_configuration",
                          return_value="Temp PID enable") as mock_conf:
            self.assertEqual(self.controller.get_atomic_value("configuration"),
                             "Temp PID enable")
        mock_conf.assert_called_once()

    def test_error_code(self):
        """'error_code' dispatches to get_error_code."""
        with patch.object(self.controller, "get_error_code", return_value=42) as mock_err:
            self.assertEqual(self.controller.get_atomic_value("error_code"), 42)
        mock_err.assert_called_once()

    def test_help(self):
        """'help' prints all items and returns None."""
        with patch("builtins.print") as mock_print:
            self.assertIsNone(self.controller.get_atomic_value("help"))
        printed = [c.args[0] for c in mock_print.call_args_list if c.args]
        for item in REGISTER_ITEMS:
            self.assertIn(item, printed)
        self.assertIn("error_code", printed)
        self.ser.write.assert_not_called()

    def test_unknown_item(self):
        """An unknown item warns and returns None without serial traffic."""
        with patch.object(self.controller, "report_warning") as mock_warn:
            self.assertIsNone(self.controller.get_atomic_value("bogus"))
        mock_warn.assert_called_once()
        self.ser.write.assert_not_called()


class TestNotImplemented(Tc4382TestCase):
    """The abstract transport hooks are stubs."""

    def test_send_command(self):
        """_send_command warns and returns None."""
        # pylint: disable=protected-access
        self.assertIsNone(self.controller._send_command("x"))

    def test_read_reply(self):
        """_read_reply warns and returns None."""
        # pylint: disable=protected-access
        self.assertIsNone(self.controller._read_reply())


class TestCli(unittest.TestCase):
    """Tests for the command-line entry point."""

    def setUp(self):
        self.device = MagicMock()
        self.device.is_connected.return_value = True
        cls_patcher = patch("tc4382.Tc4382", return_value=self.device)
        self.mock_cls = cls_patcher.start()
        self.addCleanup(cls_patcher.stop)
        port_patcher = patch("tc4382.find_port", return_value="/dev/ttyUSB0")
        self.mock_find = port_patcher.start()
        self.addCleanup(port_patcher.stop)

    def run_cli(self, *argv):
        """Run main() with argv, returning the printed lines."""
        with patch.object(sys, "argv", ["lihan", *argv]), \
                patch("builtins.print") as mock_print:
            tc4382.main()
        return [" ".join(str(a) for a in c.args) for c in mock_print.call_args_list]

    def test_no_args_prints_help(self):
        """No arguments prints help and exits 0."""
        with patch.object(sys, "argv", ["lihan"]), \
                patch("argparse.ArgumentParser.print_help") as mock_help, \
                self.assertRaises(SystemExit) as ctx:
            tc4382.main()
        self.assertEqual(ctx.exception.code, 0)
        mock_help.assert_called_once()

    def test_invalid_action(self):
        """An invalid action is rejected by argparse."""
        with patch.object(sys, "argv", ["lihan", "bogus"]), \
                patch("sys.stderr"), self.assertRaises(SystemExit) as ctx:
            tc4382.main()
        self.assertNotEqual(ctx.exception.code, 0)

    def test_no_device_found(self):
        """Exits 1 if no port is given and none is found."""
        self.mock_find.return_value = None
        with self.assertRaises(SystemExit) as ctx:
            self.run_cli("start")
        self.assertEqual(ctx.exception.code, 1)
        self.device.connect.assert_not_called()

    def test_explicit_port_and_baud(self):
        """--port and --baud are passed to connect."""
        self.run_cli("start", "--port", "/dev/ttyUSB9", "--baud", "9600")
        self.device.connect.assert_called_once_with("/dev/ttyUSB9", 9600)

    def test_get(self):
        """get prints the value."""
        self.device.get_atomic_value.return_value = 77.3
        out = self.run_cli("get", "cold_head_temp")
        self.device.connect.assert_called_once_with("/dev/ttyUSB0", 4800)
        self.device.get_atomic_value.assert_called_once_with("cold_head_temp")
        self.assertIn("77.3", out)
        self.device.disconnect.assert_called_once()

    def test_get_none_prints_nothing(self):
        """get with a None result prints nothing."""
        self.device.get_atomic_value.return_value = None
        self.assertEqual(self.run_cli("get", "cold_head_temp"), [])

    def test_get_missing_param(self):
        """get without a parameter prints an error."""
        out = self.run_cli("get")
        self.assertTrue(any("requires a parameter" in line for line in out))
        self.device.get_atomic_value.assert_not_called()

    def test_set(self):
        """set calls set_temperature with a float."""
        self.device.set_temperature.return_value = True
        out = self.run_cli("set", "77")
        self.device.set_temperature.assert_called_once_with(77.0)
        self.assertTrue(any("SUCCESS" in line for line in out))

    def test_set_failed(self):
        """set reports failure."""
        self.device.set_temperature.return_value = False
        out = self.run_cli("set", "77")
        self.assertTrue(any("FAILED" in line for line in out))

    def test_set_missing_param(self):
        """set without a value prints an error."""
        out = self.run_cli("set")
        self.assertTrue(any("requires a temperature" in line for line in out))
        self.device.set_temperature.assert_not_called()

    def test_set_non_numeric(self):
        """A non-numeric set value is caught and reported, and the port closed."""
        out = self.run_cli("set", "cold")
        self.assertTrue(any("Cryocooler error" in line for line in out))
        self.device.disconnect.assert_called_once()

    def test_start_stop_clear(self):
        """start/stop/clear call the matching driver methods."""
        for action, method in (("start", "start"), ("stop", "stop"),
                               ("clear", "fault_clear")):
            with self.subTest(action=action):
                self.device.reset_mock()
                self.device.is_connected.return_value = True
                getattr(self.device, method).return_value = True
                out = self.run_cli(action)
                getattr(self.device, method).assert_called_once_with()
                self.assertTrue(any("SUCCESS" in line for line in out))

    def test_connect_exception(self):
        """A connection error is reported and not re-raised."""
        self.device.connect.side_effect = OSError("port busy")
        self.device.is_connected.return_value = False
        out = self.run_cli("start")
        self.assertTrue(any("port busy" in line for line in out))
        self.device.disconnect.assert_not_called()

    def test_logging_disabled(self):
        """The CLI constructs the driver with logging disabled."""
        self.run_cli("stop")
        self.mock_cls.assert_called_once_with(log=False)


if __name__ == "__main__":
    unittest.main()
