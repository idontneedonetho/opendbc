import pytest

from opendbc.can import CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.prius_lta_guard import PriusLtaGuard
from opendbc.car.toyota.values import CAR, ToyotaFlags

MS = 1_000_000


def arm():
  g = PriusLtaGuard()
  g.observe(MS, MS, [1], True)
  assert g.allow(True, 2 * MS)
  return g


def test_no_ack_latches_and_blocks_reentry():
  g = arm()
  for t in (42, 82, 122, 162, 202, 242, 282):
    g.observe(t * MS, t * MS, [1], True)
    assert g.allow(True, t * MS)
  g.observe(302 * MS, 302 * MS, [5], True)
  assert g.failed and not g.allow(True, 302 * MS)
  assert not g.allow(False, 303 * MS)
  g.observe(310 * MS, 310 * MS, [1], True)
  assert not g.allow(True, 311 * MS)


def test_confirmation_loss_and_normal_disengagement():
  g = arm()
  for t in range(42, 500, 40):
    g.observe(t * MS, t * MS, [5], True)
    assert g.confirmed and g.allow(True, t * MS)
  assert not g.allow(False, 490 * MS)
  g.observe(510 * MS, 510 * MS, [1], True)
  assert not g.failed and not g.confirmed and g.allow(True, 511 * MS)
  g.observe(550 * MS, 550 * MS, [5], True)
  g.observe(590 * MS, 590 * MS, [1], True)
  assert g.failed and not g.allow(True, 590 * MS)


@pytest.mark.parametrize('timestamp, states, valid', [(1, [], True), (202, [5], True), (70, [5], False),
                                                      (70, [5, 1, 5], True), (70, [9], True), (70, [3], True)])
def test_bad_status(timestamp, states, valid):
  g = arm()
  g.observe(202 * MS if timestamp in (1, 202) else 70 * MS, timestamp * MS, states, valid)
  assert g.failed


def test_prior_active_is_not_ack_and_no_cached_status():
  g = PriusLtaGuard()
  g.observe(MS, MS, [5], True)
  assert g.allow(True, 2 * MS)
  assert not g.confirmed
  for t in (42, 82, 122, 162, 202, 242, 282):
    g.observe(t * MS, MS, [], True)
    if t >= 201:
      assert g.failed
  g = arm()
  g.observe(10 * MS, MS, [], True)
  assert not g.confirmed
  assert not g.allow(True, 203 * MS)


def test_ipc_clock_skew_and_driver_override_recovery():
  g = PriusLtaGuard()
  g.observe(100 * MS, 100 * MS, [1], True)
  assert g.allow(True, 105 * MS)
  g.observe(103 * MS, 100 * MS, [], True)
  assert not g.failed and not g.confirmed
  g.observe(140 * MS, 140 * MS, [5], True)
  assert g.confirmed and not g.failed

  assert g.allow(True, 160 * MS, demanding_torque=False)
  g.observe(180 * MS, 180 * MS, [1], True)
  assert not g.failed
  assert not g.allow(False, 200 * MS)
  g.observe(210 * MS, 210 * MS, [5], True)
  assert g.allow(True, 220 * MS, demanding_torque=True)
  assert not g.confirmed and not g.failed
  g.observe(250 * MS, 250 * MS, [5], True)
  assert g.confirmed and not g.failed


def test_controller_x3_empty_drain_and_override_angle_reset():
  cp = CarInterface.get_params(CAR.TOYOTA_PRIUS, gen_empty_fingerprint(), [], False, False, False)
  cp.flags |= ToyotaFlags.ANGLE_CONTROL.value
  cp.steerControlType = structs.CarParams.SteerControlType.angle
  ci = CarInterface(cp)
  assert ci.CS.lta_guard is not None

  ci.CS.lta_guard.observe(100 * MS, 100 * MS, [1], True)
  # Empty CAN drain while bus is valid must not fault or clobber readiness
  ci.CS.out = structs.CarState(canValid=True, steeringAngleDeg=7.5, steeringAngleOffsetDeg=0.5, steeringTorque=0.0, vEgoRaw=10.0).as_reader()
  cc = structs.CarControl(enabled=True, latActive=True, actuators=structs.CarControl.Actuators(steeringAngleDeg=9.0)).as_reader()
  _, sends = ci.apply(cc, 110 * MS)
  dec = CANParser('toyota_nodsu_pt_generated', [(401, 0)], 0)
  lta = next(d for addr, d, bus in sends if addr == 401 and bus == 0)
  dec.update([(110 * MS, [(401, lta, 0)])])
  assert dec.vl[401]['SETME_X3'] == 3 and dec.vl[401]['STEER_REQUEST'] == 1

  ci.CS.lta_guard.observe(140 * MS, 140 * MS, [5], True)
  # Full driver torque override (> MAX_USER_TORQUE) drops STEER_REQUEST and resets last_angle to measured angle
  ci.CS.out = structs.CarState(canValid=True, steeringAngleDeg=12.0, steeringAngleOffsetDeg=0.5, steeringTorque=600.0, vEgoRaw=10.0).as_reader()
  ci.CC.frame = 2
  _, sends = ci.apply(cc, 150 * MS)
  lta = next(d for addr, d, bus in sends if addr == 401 and bus == 0)
  dec.update([(150 * MS, [(401, lta, 0)])])
  assert dec.vl[401]['STEER_REQUEST'] == 0 and abs(ci.CC.last_angle - 12.5) < 1e-6
  ci.CS.lta_guard.observe(180 * MS, 180 * MS, [1], True)
  assert not ci.CS.lta_guard.failed
