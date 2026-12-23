import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.carcontroller import update_permit_braking
from opendbc.car.toyota.values import CAR, DBC

AudibleAlert = structs.CarControl.HUDControl.AudibleAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState
TopFlags = structs.TopFlags


class Car:
  def __init__(self, top_params=0):
    car = CAR.TOYOTA_COROLLA_TSS2
    CP = interfaces[car].get_params(car, {i: {} for i in range(8)}, [], False, False, top_params, docs=False)
    self.CI = interfaces[car](CP)
    self.CS = self.CI.CS
    self.parser = CANParser(DBC[car][Bus.pt], [("LKAS_HUD", 0), ("ACC_CONTROL", 0), ("STEERING_LKA", 0)], 0)
    self.nanos = 0

  def step(self, alert=AudibleAlert.none, accel=0., v_ego=20., v_cruise=25., lead=False, steering_rate=0., stopping=False):
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True)
    CC.actuators.accel = accel
    CC.actuators.longControlState = LongCtrlState.stopping if stopping else LongCtrlState.pid
    CC.hudControl.audibleAlert = alert
    CC.hudControl.leadVisible = lead
    out = structs.CarState(vEgo=v_ego, steeringRateDeg=steering_rate)
    out.cruiseState.speed = v_cruise
    self.CS.out = out.as_reader()
    self.nanos += int(1e7)
    _, msgs = self.CI.CC.update(CC.as_reader(), self.CS, self.nanos)
    self.parser.update([(self.nanos, msgs)])
    return self.parser.vl, [m for m in msgs if m[0] == 0x412]


@pytest.mark.parametrize("alert, chimes", [
  (AudibleAlert.prompt, True), (AudibleAlert.refuse, True),
  (AudibleAlert.engage, False), (AudibleAlert.promptDistracted, False), (AudibleAlert.warningImmediate, False),
])
def test_dash_chime(alert, chimes):
  car = Car(TopFlags.ToyotaDashChime)
  car.step()
  vl, sent = car.step(alert)
  assert (vl["LKAS_HUD"]["TWO_BEEPS"] == 1) == chimes
  assert bool(sent) == chimes  # right away
  assert vl["LKAS_HUD"]["LDA_ALERT"] == 0
  # it's over long before the alert is
  for _ in range(100):
    vl, _ = car.step(alert)
  assert vl["LKAS_HUD"]["TWO_BEEPS"] == 0


def test_dash_chime_repeats_for_a_new_alert():
  car = Car(TopFlags.ToyotaDashChime)
  for _ in range(2):
    assert car.step(AudibleAlert.prompt)[0]["LKAS_HUD"]["TWO_BEEPS"] == 1
    for _ in range(100):
      vl, _ = car.step()
    assert vl["LKAS_HUD"]["TWO_BEEPS"] == 0


def test_no_dash_chime_by_default():
  car = Car()
  assert all(car.step(AudibleAlert.prompt)[0]["LKAS_HUD"]["TWO_BEEPS"] == 0 for _ in range(50))


def test_permit_braking_is_unchanged_without_the_coast_mode():
  for v_ego in (0., 10., 30.):
    for lead in (True, False):
      assert update_permit_braking(False, 0.19, v_ego, 25., lead, False)
      assert not update_permit_braking(True, 0.31, v_ego, 25., lead, False)
      assert update_permit_braking(True, 0.25, v_ego, 25., lead, False)
      assert not update_permit_braking(False, 0.25, v_ego, 25., lead, False)


@pytest.mark.parametrize("state, accel, brakes", [
  ({"lead": True}, -0.05, False), ({"lead": True}, -0.11, True),
  ({}, -0.25, False), ({}, -0.31, True),
  ({}, -3.5, True), ({"lead": True}, -3.5, True),
  ({"v_ego": 14.}, 0., True),  # below the band
  ({"v_ego": 26.5}, -0.1, True),  # over the set speed
  ({"v_ego": 0., "stopping": True}, 0., True),
])
def test_coast_mode(state, accel, brakes):
  car = Car(TopFlags.ToyotaCoastMode)
  for _ in range(60):
    vl, _ = car.step(accel=0.5, v_ego=20.)
  assert vl["ACC_CONTROL"]["PERMIT_BRAKING"] == 0
  for _ in range(60):
    vl, _ = car.step(accel=accel, **state)
  assert vl["ACC_CONTROL"]["PERMIT_BRAKING"] == brakes


@pytest.mark.parametrize("top_params, rate, cuts", [(0, 90, False), (0, 110, True), (TopFlags.ToyotaEarlySteerCut, 90, True),
                                                    (TopFlags.ToyotaEarlySteerCut, 70, False)])
def test_early_steer_cut(top_params, rate, cuts):
  car = Car(top_params)
  requests = [car.step(steering_rate=rate)[0]["STEERING_LKA"]["STEER_REQUEST"] for _ in range(100)]
  assert (0 in requests) == cuts
  # panda needs at least 18 requests between the cuts, and only allows one frame without
  gaps = [i for i, r in enumerate(requests) if r == 0]
  assert all(b - a == 19 for a, b in zip(gaps, gaps[1:], strict=False))
