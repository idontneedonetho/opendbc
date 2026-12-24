import pytest

from opendbc.car.toyota.prius_lta_guard import PriusLtaGuard

MS = 1_000_000


def arm():
  g = PriusLtaGuard()
  g.observe(MS, MS, [1], True)
  assert g.allow(True, 2 * MS)
  return g


def test_no_ack_latches_and_blocks_reentry():
  g = arm()
  for t in (42, 82, 121):
    g.observe(t * MS, t * MS, [1], True)
    assert g.allow(True, t * MS)
  g.observe(122 * MS, 122 * MS, [5], True)
  assert g.failed and not g.allow(True, 122 * MS)
  assert not g.allow(False, 123 * MS)
  g.observe(130 * MS, 130 * MS, [1], True)
  assert not g.allow(True, 131 * MS)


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


@pytest.mark.parametrize('timestamp, states, valid', [(1, [], True), (102, [5], True), (70, [5], False),
                                                      (70, [5, 1, 5], True), (70, [9], True), (70, [3], True)])
def test_bad_status(timestamp, states, valid):
  g = arm()
  g.observe(102 * MS if timestamp in (1, 102) else 70 * MS, timestamp * MS, states, valid)
  assert g.failed


def test_prior_active_is_not_ack_and_no_cached_status():
  g = PriusLtaGuard()
  g.observe(MS, MS, [5], True)
  assert not g.allow(True, 2 * MS)
  g = arm()
  g.observe(10 * MS, MS, [], True)
  assert not g.confirmed
  assert not g.allow(True, 103 * MS)
