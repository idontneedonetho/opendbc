#!/usr/bin/env python3
import unittest

from opendbc.can import CANPacker
from opendbc.car.structs import CarParams
from opendbc.car.toyota.values import ToyotaSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common


class TestToyotaAolSafety(unittest.TestCase):
  DBC = "toyota_nodsu_pt_generated"

  def _setup(self, aol: bool = True, eps_scale: int = 54):
    safety = libsafety_py.libsafety
    param = eps_scale | (ToyotaSafetyFlags.AOL if aol else 0)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
    safety.init_tests()
    packer = CANPacker(self.DBC)
    return safety, packer

  def _rx_1d2(self, safety, packer, active: bool):
    addr, dat, bus = packer.make_can_msg("PCM_CRUISE", 0, {"CRUISE_ACTIVE": int(active), "GAS_RELEASED": 1})
    safety.safety_rx_hook(common.make_msg(bus, addr, dat=dat))

  def _rx_1d3(self, safety, packer, main_on: bool):
    addr, dat, bus = packer.make_can_msg("PCM_CRUISE_2", 0, {"MAIN_ON": int(main_on)})
    safety.safety_rx_hook(common.make_msg(bus, addr, dat=dat))

  def _rx_260(self, safety, packer, driver_torque: int, eps_torque: int = 0):
    addr, dat, bus = packer.make_can_msg("STEER_TORQUE_SENSOR", 0, {
      "STEER_TORQUE_DRIVER": driver_torque,
      "STEER_TORQUE_EPS": eps_torque,
    })
    safety.safety_rx_hook(common.make_msg(bus, addr, dat=dat))

  def _rx_412(self, safety, packer, lkas_status: int, bus: int = 2):
    addr, dat, _ = packer.make_can_msg("LKAS_HUD", 0, {"LKAS_STATUS": lkas_status})
    safety.safety_rx_hook(common.make_msg(bus, addr, dat=dat))

  def _tx_2e4_ok(self, safety, packer, torque: int = 15, req: bool = True) -> bool:
    addr, dat, bus = packer.make_can_msg("STEERING_LKA", 0, {"STEER_TORQUE_CMD": torque, "STEER_REQUEST": int(req)})
    return bool(safety.safety_tx_hook(common.make_msg(bus, addr, dat=dat)))

  def _tx_343_ok(self, safety, packer, accel: float = 0.5) -> bool:
    addr, dat, bus = packer.make_can_msg("ACC_CONTROL", 0, {"ACCEL_CMD": accel})
    return bool(safety.safety_tx_hook(common.make_msg(bus, addr, dat=dat)))

  def test_aol_holds_lat_blocks_long_and_drops_on_grab(self):
    safety, packer = self._setup(aol=True)
    self._rx_1d3(safety, packer, True)
    self._rx_1d2(safety, packer, False)
    self.assertFalse(self._tx_2e4_ok(safety, packer))

    # Engage cruise -> both lat and long allowed
    self._rx_1d2(safety, packer, True)
    self.assertTrue(self._tx_343_ok(safety, packer, 0.5))
    self.assertTrue(self._tx_2e4_ok(safety, packer, 15))

    # Grabbing while engaged does NOT disarm AOL
    for _ in range(20):
      self._rx_260(safety, packer, 250)

    # Disengage cruise -> long blocked, lat still allowed
    self._rx_1d2(safety, packer, False)
    self.assertFalse(self._tx_343_ok(safety, packer, 0.5))
    self.assertTrue(self._tx_2e4_ok(safety, packer, 30))

    # Sub-threshold torque (140) and short spike (4 frames @ 200) keep AOL alive
    for _ in range(10):
      self._rx_260(safety, packer, 140)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 45))
    for _ in range(4):
      self._rx_260(safety, packer, 200)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 60))
    # Reset counter with a calm frame
    self._rx_260(safety, packer, 0)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 75))

    # Sustained grab (>150 for 5 frames @ 50 Hz = 0.1 s) drops AOL and locks it out
    for _ in range(5):
      self._rx_260(safety, packer, -151)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 75))

    # Letting go does NOT snap AOL back on
    for _ in range(10):
      self._rx_260(safety, packer, 0)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 15))

    # Re-engaging cruise re-arms AOL
    self._rx_1d2(safety, packer, True)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 15))

    # MAIN_ON off drops AOL immediately
    self._rx_1d2(safety, packer, False)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 30))
    self._rx_1d3(safety, packer, False)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 30))

  def test_without_aol_flag_disengage_blocks_lat(self):
    safety, packer = self._setup(aol=False)
    self._rx_1d3(safety, packer, True)
    self._rx_1d2(safety, packer, True)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 15))
    self._rx_1d2(safety, packer, False)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 15))

  def test_aol_lkas_button_toggle_and_boot_off(self):
    safety, packer = self._setup(aol=True)
    self._rx_1d3(safety, packer, True)
    self._rx_1d2(safety, packer, False)

    # First LKAS_STATUS sample (even if 1) seeds state and leaves AOL OFF
    self._rx_412(safety, packer, 1)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 15))

    # Warning/active values 2 and 3 do not toggle AOL
    self._rx_412(safety, packer, 2)
    self._rx_412(safety, packer, 3)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 15))

    # Non-camera bus 0x412 is ignored (does not toggle AOL)
    self._rx_412(safety, packer, 0, bus=1)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 15))

    # Physical toggle 1 -> 0 on bus 2 turns AOL ON (long still blocked)
    self._rx_412(safety, packer, 0)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 15))
    self.assertFalse(self._tx_343_ok(safety, packer, 0.5))

    # Pressing again (0 -> 1) while disengaged turns AOL OFF
    self._rx_412(safety, packer, 1)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 15))

    # Toggle ignored while fully engaged
    self._rx_1d2(safety, packer, True)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 15))
    self._rx_412(safety, packer, 0)
    self._rx_1d2(safety, packer, False)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 30))

    # Grab drops AOL; pressing LKA while disengaged re-arms it
    for _ in range(5):
      self._rx_260(safety, packer, 200)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 30))
    self._rx_412(safety, packer, 1)
    self.assertTrue(self._tx_2e4_ok(safety, packer, 15))

    # MAIN_ON off drops AOL and blocks toggling ON
    self._rx_1d3(safety, packer, False)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 15))
    self._rx_412(safety, packer, 0)
    self.assertFalse(self._tx_2e4_ok(safety, packer, 15))


if __name__ == "__main__":
  unittest.main()
