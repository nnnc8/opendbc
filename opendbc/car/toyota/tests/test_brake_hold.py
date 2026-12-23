import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.carstate import BRAKEHOLD_PRESS_FORCE
from opendbc.car.toyota.values import CAR, DBC

DRIVE, REVERSE, PARK, NEUTRAL = 0, 16, 32, 8
WHEELS = ("WHEEL_SPEED_FR", "WHEEL_SPEED_FL", "WHEEL_SPEED_RR", "WHEEL_SPEED_RL")
LIGHT_PRESS = 1800
FIRM_PRESS = LIGHT_PRESS + BRAKEHOLD_PRESS_FORCE + 400


class Corolla:
  """A Corolla Hybrid with the brake hold on, that has just been driven at 40 km/h"""
  def __init__(self, on_press: bool):
    interface = interfaces[CAR.TOYOTA_COROLLA_TSS2]
    top_params = structs.TopFlags.ToyotaAutoBrakeHold | (structs.TopFlags.ToyotaBrakeHoldOnPress if on_press else 0)
    hybrid = structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.hybrid)
    CP = interface.get_params(CAR.TOYOTA_COROLLA_TSS2, gen_empty_fingerprint(), [hybrid], False, False, top_params, False)
    self.CI = interface(CP)
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    self.frame = 0
    self.drive(1., kph=40, gas=True)

  def drive(self, seconds, kph=0., force=0, gas=False, gear=DRIVE, engaged=False, main_on=True, slope=0):
    """returns whether the brake hold is on at the end"""
    for _ in range(round(seconds * 100)):
      self.CI.update([(self.frame * 10_000_000, [
        self.packer.make_can_msg("WHEEL_SPEEDS", 0, dict.fromkeys(WHEELS, kph)),
        self.packer.make_can_msg("PCM_CRUISE", 0, {"GAS_RELEASED": not gas, "CRUISE_ACTIVE": engaged, "CRUISE_STATE": 8 if engaged else 0}),
        self.packer.make_can_msg("PCM_CRUISE_2", 0, {"MAIN_ON": main_on}),
        self.packer.make_can_msg("GEAR_PACKET", 0, {"GEAR": gear}),
        self.packer.make_can_msg("BRAKE_MODULE", 0, {"BRAKE_PRESSED": force > 0}),
        self.packer.make_can_msg("BRAKE", 0, {"BRAKE_FORCE": force}),
        self.packer.make_can_msg("VSC1S07", 0, {"ASLP": slope}),
        self.packer.make_can_msg("PRE_COLLISION_2", 2, {}),
      ])])
      self.frame += 1
    return self.CI.CS.out.brakeholdGovernor

  def stop_and_hold(self, on_press):
    self.drive(0.9, force=LIGHT_PRESS)
    assert self.drive(0.3, force=FIRM_PRESS if on_press else LIGHT_PRESS)


class TestBrakeHold:
  def test_automatic(self):
    car = Corolla(on_press=False)
    assert not car.drive(1., force=LIGHT_PRESS)
    assert car.drive(0.1, force=LIGHT_PRESS)
    assert car.drive(10.)

  def test_on_press_ignores_a_normal_stop(self):
    car = Corolla(on_press=True)
    assert not car.drive(5., force=LIGHT_PRESS)
    # the foot settling
    assert not car.drive(1., force=LIGHT_PRESS + 400)
    # slowly pressing harder isn't asking for it either
    for force in range(LIGHT_PRESS, int(FIRM_PRESS) + 1000, 200):
      assert not car.drive(0.2, force=force)

  def test_on_press(self):
    car = Corolla(on_press=True)
    car.stop_and_hold(True)
    assert car.drive(10.)

  def test_first_stop_after_start(self):
    # no brake force seen before this stop must not look like pressing harder
    assert not Corolla(on_press=True).drive(0.1, force=FIRM_PRESS)

  @pytest.mark.parametrize("on_press", [False, True])
  def test_brake_again_lets_go(self, on_press):
    car = Corolla(on_press)
    car.stop_and_hold(on_press)
    assert car.drive(2.)
    assert not car.drive(0.02, force=LIGHT_PRESS)
    assert not car.drive(3., force=FIRM_PRESS)
    assert not car.drive(3.)
    # and is back at the next stop
    car.drive(2., kph=5)
    car.stop_and_hold(on_press)

  @pytest.mark.parametrize("on_press", [False, True])
  @pytest.mark.parametrize("driver", [{"gas": True}, {"main_on": False}, {"gear": REVERSE}, {"gear": PARK}, {"kph": 1.}, {"slope": -4}])
  def test_lets_go(self, on_press, driver):
    car = Corolla(on_press)
    car.stop_and_hold(on_press)
    assert not car.drive(0.02, **driver)

  @pytest.mark.parametrize("on_press", [False, True])
  @pytest.mark.parametrize("driver", [{"main_on": False}, {"gear": REVERSE}, {"gear": PARK}, {"slope": -4}])
  def test_never_comes_on(self, on_press, driver):
    car = Corolla(on_press)
    for force in (LIGHT_PRESS, FIRM_PRESS):
      assert not car.drive(2., force=force, **driver)

  @pytest.mark.parametrize("on_press", [False, True])
  def test_takes_over_from_openpilot_without_the_pedal(self, on_press):
    car = Corolla(on_press)
    assert not car.drive(5., engaged=True)
    assert not car.drive(1.)
    assert car.drive(5.)

  def test_automatic_needs_the_brake(self):
    car = Corolla(on_press=False)
    assert not car.drive(5., gear=NEUTRAL)

  def test_automatic_not_while_parking(self):
    car = Corolla(on_press=False)
    car.drive(3., kph=4, gear=REVERSE)
    car.drive(3., kph=8)
    assert not car.drive(5., force=LIGHT_PRESS)
    car.drive(3., kph=20)
    car.stop_and_hold(False)

  def test_on_press_works_while_parking(self):
    car = Corolla(on_press=True)
    car.drive(3., kph=4, gear=REVERSE)
    car.drive(3., kph=8)
    car.stop_and_hold(True)
