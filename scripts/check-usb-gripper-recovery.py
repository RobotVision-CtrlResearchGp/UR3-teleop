"""Offline CRC read-recovery regressions; no serial port is opened."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import minimalmodbus
from real.robotiq_modbus import RobotiqModbusGripper, GripperNotReadyError

WORDS=[0x3100,0x00ff,0xe300]
def crc(): return minimalmodbus.InvalidResponseError('Checksum error in rtu mode: simulated bad frame')
def driver(responses):
    g=RobotiqModbusGripper('/dev/mock')
    g._device=Mock()
    g._device.read_registers.side_effect=responses
    return g

class RecoveryTests(unittest.TestCase):
    def test_healthy_status_is_read_once(self):
        g=driver([WORDS])
        self.assertEqual(g.read_status().actual_position,227)
        self.assertEqual(g._device.read_registers.call_count,1)
        g._device.write_registers.assert_not_called()
    def test_single_crc_repeats_only_read_and_publishes_new_valid_status(self):
        g=driver([crc(),WORDS])
        self.assertTrue(g.read_status().ready)
        self.assertEqual(g._device.read_registers.call_count,2)
        for call in g._device.read_registers.call_args_list:
            self.assertEqual(call.args,(2000,3))
            self.assertEqual(call.kwargs,dict(functioncode=3))
        self.assertEqual(g.communication_stats,dict(status_reads=1,crc_errors=1,recovered_reads=1,failed_reads=0))
        g._device.write_registers.assert_not_called()
    def test_two_bad_frames_fail_without_a_third_attempt_or_actuator_write(self):
        g=driver([crc(),crc(),WORDS])
        with self.assertRaises(minimalmodbus.InvalidResponseError): g.read_status()
        self.assertEqual(g._device.read_registers.call_count,2)
        self.assertEqual(g.communication_stats['failed_reads'],1)
        g._device.write_registers.assert_not_called()
    def test_non_crc_protocol_or_timeout_is_not_retried(self):
        for error in (minimalmodbus.NoResponseError('no response'),
                      minimalmodbus.InvalidResponseError('Wrong slave address')):
            g=driver([error,WORDS])
            with self.subTest(error=error),self.assertRaises(type(error)): g.read_status()
            self.assertEqual(g._device.read_registers.call_count,1)
    def test_late_status_and_insufficient_retry_budget_fail(self):
        g=driver([WORDS])
        with patch('real.robotiq_modbus.time.monotonic',side_effect=[0.,.21,.22]):
            with self.assertRaises(TimeoutError): g.read_status()
        g=driver([crc(),WORDS])
        with patch('real.robotiq_modbus.time.monotonic',side_effect=[0.,.11,.12]):
            with self.assertRaises(minimalmodbus.InvalidResponseError): g.read_status()
        self.assertEqual(g._device.read_registers.call_count,1)
    def test_fault_does_not_activate_or_move(self):
        g=driver([[0x3100,0x09ff,0xe300]])
        with self.assertRaises(GripperNotReadyError): g.move(23)
        g._device.write_registers.assert_not_called()
    def test_move_write_crc_is_never_retried(self):
        g=driver([WORDS])
        g._device.write_registers.side_effect=crc()
        with self.assertRaises(minimalmodbus.InvalidResponseError): g.move(23)
        self.assertEqual(g._device.write_registers.call_count,1)
        self.assertEqual(g._device.write_registers.call_args.args[0],1000)
        self.assertEqual(g._device.write_registers.call_args.args[1][0],9<<8)

if __name__=='__main__': unittest.main(verbosity=2)
