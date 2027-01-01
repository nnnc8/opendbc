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

  def step(self, alert=AudibleAlert.none, accel=0., v_ego=20., v_cruise=25., lead=False, steering_rate=0., stopping=False,
           lat_active=True, driver_torque=0., eps_active=True, can_valid=True, depart=False):
    CC = structs.CarControl(enabled=True, latActive=lat_active, longActive=True)
    CC.hudControl.leftLaneVisible = CC.hudControl.rightLaneVisible = True
    CC.hudControl.leftLaneDepart = depart
    CC.actuators.accel = accel
    CC.actuators.longControlState = LongCtrlState.stopping if stopping else LongCtrlState.pid
    CC.hudControl.audibleAlert = alert
    CC.hudControl.leadVisible = lead
    out = structs.CarState(vEgo=v_ego, steeringRateDeg=steering_rate, steeringTorque=driver_torque, canValid=can_valid)
    out.cruiseState.speed = v_cruise
    self.CS.eps_active = eps_active
    self.CS.out = out.as_reader()
    self.nanos += int(1e7)
    _, msgs = self.CI.CC.update(CC.as_reader(), self.CS, self.nanos)
    self.sent = msgs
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


NOT_STEERING = [{"lat_active": False}, {"driver_torque": 600.}, {"eps_active": False}, {"can_valid": False}]
GREEN = {"LKAS_STATUS": 2, "BARRIERS": 1, "LEFT_LINE": 1, "RIGHT_LINE": 1}
WHITE = {"LKAS_STATUS": 1, "BARRIERS": 0, "LEFT_LINE": 2, "RIGHT_LINE": 2}


class ClusterCar(Car):
  shown = None

  def hud(self, frames, **kwargs):
    """Everything that the instrument cluster shows during these frames"""
    seen = []
    for _ in range(frames):
      vl, sent = self.step(**kwargs)
      now = {k: vl["LKAS_HUD"][k] for k in GREEN}
      assert sent or now == self.shown  # changes go out right away
      self.shown = now
      if now not in seen[-1:]:
        seen.append(now)
    return seen


def test_cluster_steering_turns_green_after_a_second():
  car = ClusterCar(TopFlags.ToyotaClusterSteering)
  assert car.hud(99) == [WHITE]
  assert car.hud(1) == [GREEN]
  assert car.hud(1000) == [GREEN]


@pytest.mark.parametrize("reason", NOT_STEERING)
def test_cluster_steering_turns_white_at_once(reason):
  car = ClusterCar(TopFlags.ToyotaClusterSteering)
  car.hud(200)
  assert car.hud(1, **reason) == [WHITE]
  # and doesn't flicker
  assert car.hud(99) == [WHITE]
  assert car.hud(1) == [GREEN]


@pytest.mark.parametrize("reason", NOT_STEERING)
def test_cluster_steering_stays_white(reason):
  assert ClusterCar(TopFlags.ToyotaClusterSteering).hud(500, **reason) == [WHITE]


def test_cluster_steering_keeps_the_lane_departure():
  car = ClusterCar(TopFlags.ToyotaClusterSteering)
  assert car.hud(300, depart=True)[-1] == GREEN | {"LEFT_LINE": 3}
  assert car.hud(300, depart=True, lat_active=False)[-1] == WHITE | {"LEFT_LINE": 3}


def test_cluster_steering_changes_nothing_else():
  """The other messages are the same as without it, and without it nothing depends on the EPS"""
  default, cluster = Car(), Car(TopFlags.ToyotaClusterSteering)
  for frame in range(2000):
    state = NOT_STEERING[frame // 100 % 4] if frame // 200 % 2 else {}
    for car in (default, cluster):
      car.step(**state)
    assert [m for m in default.sent if m[0] != 0x412] == [m for m in cluster.sent if m[0] != 0x412]
    assert bool([m for m in default.sent if m[0] == 0x412]) == (frame % 20 == 0)
    hud = default.parser.vl["LKAS_HUD"]
    assert (hud["LKAS_STATUS"], hud["LEFT_LINE"], hud["RIGHT_LINE"]) == (1, 1, 1)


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
