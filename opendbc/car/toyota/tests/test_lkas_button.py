import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import CarState
from opendbc.car.toyota.carstate import LDA_FAULTS
from opendbc.car.toyota.values import CAR, DBC

ButtonType = CarState.ButtonEvent.Type

# what the camera of a Lexus NX sent for its lane departure alert. The message is there for 6 seconds after it was turned on
OFF = {"LKAS_STATUS": 0, "LEFT_LINE": 0, "RIGHT_LINE": 0, "LDW_EXIST": 1}
TURNED_ON = OFF | {"LKAS_STATUS": 1, "LEFT_LINE": 2, "RIGHT_LINE": 2, "LDA_ON_MESSAGE": 1}
ON = OFF | {"LKAS_STATUS": 1, "LEFT_LINE": 2, "RIGHT_LINE": 2}
SEES_LINES = OFF | {"LKAS_STATUS": 1, "LEFT_LINE": 1, "RIGHT_LINE": 1}
DEPARTS = OFF | {"LKAS_STATUS": 1, "LEFT_LINE": 3, "RIGHT_LINE": 1}
UNAVAILABLE = OFF | {"LEFT_LINE": 2, "RIGHT_LINE": 2, "LDA_UNAVAILABLE": 1}
EMPTY: dict[str, int] = {}
NOTHING = None  # the camera sends nothing


class Camera:
  def __init__(self, car=CAR.TOYOTA_COROLLA_TSS2):
    self.CI = interfaces[car](interfaces[car].get_non_essential_params(car))
    self.packer = CANPacker(DBC[car][Bus.pt])
    self.nanos = 0
    self.CI.update([])  # the parser starts to listen for a message when it's read for the first time

  def send(self, *messages):
    """how often the button was pressed, for every message. Each is sent for a second"""
    presses = []
    for values in messages:
      count = 0
      for i in range(100):
        self.nanos += int(1e7)
        msgs = [self.packer.make_can_msg("LKAS_HUD", 2, values)] if i % 100 == 0 and values is not NOTHING else []
        events = [be.pressed for be in self.CI.update([(self.nanos, msgs)]).buttonEvents if be.type == ButtonType.lkas]
        assert events in ([], [True, False])
        count += len(events) // 2
      presses.append(count)
    return presses


def test_every_press_counts():
  assert Camera().send(ON, OFF, TURNED_ON, OFF, TURNED_ON, ON, OFF, TURNED_ON) == [0, 1, 1, 1, 1, 0, 1, 1]


def test_what_the_camera_sees_is_no_press():
  assert not any(Camera().send(ON, SEES_LINES, DEPARTS, SEES_LINES, UNAVAILABLE, ON, UNAVAILABLE, SEES_LINES))


@pytest.mark.parametrize("first", [ON, OFF, UNAVAILABLE, SEES_LINES])
def test_no_press_at_the_start(first):
  assert not any(Camera().send(first, first))


@pytest.mark.parametrize("fault", LDA_FAULTS)
def test_a_fault_is_no_press(fault):
  assert not any(Camera().send(ON, OFF | {fault: 1}, ON, OFF | {fault: 1}, OFF, ON))


@pytest.mark.parametrize("first", [OFF, EMPTY, SEES_LINES, UNAVAILABLE])
@pytest.mark.parametrize("seconds", [1, 3, 20])
def test_the_camera_comes_back(seconds, first):
  camera = Camera()
  assert not any(camera.send(ON, ON, *[NOTHING] * seconds, first, OFF, OFF)[:-2])
  # the button works again afterwards
  assert camera.send(TURNED_ON, ON, OFF) == [1, 0, 1]


def test_an_empty_message_is_no_press():
  assert not any(Camera().send(ON, EMPTY, ON, EMPTY, OFF, ON))


def test_turned_off_during_a_fault():
  assert Camera().send(ON, UNAVAILABLE, OFF, TURNED_ON) == [0, 0, 1, 1]


def test_other_cars_stay_the_same():
  # they were never recorded
  assert Camera(CAR.TOYOTA_COROLLA).send(ON, OFF, TURNED_ON, OFF) == [0, 0, 0, 0]
