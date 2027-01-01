import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import CarState
from opendbc.car.toyota.values import CAR, DBC

EngineState = CarState.EngineState
OFF, RUNNING, NOTHING = {"ENGINE_RUNNING": 0}, {"ENGINE_RUNNING": 1, "RPM": 1200}, None


def drive(*messages):
  """The state at the end of every two seconds"""
  car = CAR.TOYOTA_COROLLA_TSS2
  CI = interfaces[car](interfaces[car].get_non_essential_params(car))
  packer = CANPacker(DBC[car][Bus.pt])
  states, nanos = [], 0
  for values in messages:
    for i in range(200):
      nanos += int(1e7)
      msgs = [packer.make_can_msg("WHEEL_SPEEDS", 0, {})]
      if values is not NOTHING and i % 2 == 0:
        msgs.append(packer.make_can_msg("ENGINE_RPM", 0, values))
      CS = CI.update([(nanos, msgs)])
    states.append(CS.engineState)
  return states


def test_engine_state():
  assert drive(OFF, RUNNING, OFF) == [EngineState.off, EngineState.running, EngineState.off]


def test_unknown_without_the_message():
  # and not off, which is what an empty message looks like
  assert drive(NOTHING, OFF, NOTHING, RUNNING) == [EngineState.unknown, EngineState.off, EngineState.unknown, EngineState.running]


@pytest.mark.parametrize("car", CAR)
def test_the_message_is_optional(car):
  CI = interfaces[car](interfaces[car].get_non_essential_params(car))
  parser = CI.can_parsers[Bus.pt]
  assert CI.update([]).engineState == EngineState.unknown
  assert parser.message_states[parser.dbc.name_to_msg["ENGINE_RPM"].address].ignore_alive
