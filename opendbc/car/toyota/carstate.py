import copy
from collections import deque

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, DT_CTRL, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.interfaces import CarStateBase
from opendbc.car.toyota.values import ToyotaFlags, CAR, DBC, STEER_THRESHOLD, NO_STOP_TIMER_CAR, \
                                                  TSS2_CAR, RADAR_ACC_CAR, EPS_SCALE, UNSUPPORTED_DSU_CAR, \
                                                  SECOC_CAR

ButtonType = structs.CarState.ButtonEvent.Type
SteerControlType = structs.CarParams.SteerControlType

# These steering fault definitions seem to be common across LKA (torque) and LTA (angle):
# - high steer rate fault: goes to 21 or 25 for 1 frame, then 9 for 2 seconds
# - lka/lta msg drop out: goes to 9 then 11 for a combined total of 2 seconds, then 3.
#     if using the other control command, goes directly to 3 after 1.5 seconds
# - initializing: LTA can report 0 as long as STEER_TORQUE_SENSOR->STEER_ANGLE_INITIALIZING is 1,
#     and is a catch-all for LKA
TEMP_STEER_FAULTS = (0, 9, 11, 21, 25)
# - lka/lta msg drop out: 3 (recoverable)
# - prolonged high driver torque: 17 (permanent)
PERM_STEER_FAULTS = (3, 17)
EPS_ACTIVE = 5  # follows the torque or angle that openpilot asks for

# when the lane lines disappear together with one of these, the camera did it and not the driver
LDA_FAULTS = ("LDA_UNAVAILABLE", "LDA_UNAVAILABLE_QUIET", "LDA_MALFUNCTION", "LDA_FRONT_CAMERA_BLOCKED", "ADJUSTING_CAMERA", "LDA_MESSAGES")
# the camera sends the lane lines every second, and at once when something changes. After a longer gap it may have restarted
LDA_MAX_GAP = 1.5e9  # ns

ENGINE_STATE_MAX_AGE = 1_000_000_000  # ns, it is sent at 42 Hz

# after reverse or park, the guarded brake hold comes back once the car has gone faster than this
BRAKEHOLD_REARM_SPEED = 15. * CV.KPH_TO_MS
# or the driver asks for it by pressing the brake this much harder, this quickly, once stopped. on a recorded 2019 Altis
# Hybrid the force changed by at most 400 N in that time in ordinary stops, and a firm press reached 6400 N
BRAKEHOLD_PRESS_FORCE = 1500.  # N
BRAKEHOLD_PRESS_FRAMES = 50

# the foot has to be off the brake for this long before pressing it again lets go, so that easing off for a moment doesn't
BRAKEHOLD_RELEASE_FRAMES = 30


class AccelPersonality:
    sport = 0
    normal = 1
    eco = 2
    stock = 3


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.eps_torque_scale = EPS_SCALE[CP.carFingerprint] / 100.
    self.cluster_speed_hyst_gap = CV.KPH_TO_MS / 2.
    self.cluster_min_speed = CV.KPH_TO_MS / 2.

    if CP.flags & ToyotaFlags.SECOC.value:
      self.shifter_values = can_define.dv["GEAR_PACKET_HYBRID"]["GEAR"]
    else:
      self.shifter_values = can_define.dv["GEAR_PACKET"]["GEAR"]

    # On cars with cp.vl["STEER_TORQUE_SENSOR"]["STEER_ANGLE"]
    # the signal is zeroed to where the steering angle is at start.
    # Need to apply an offset as soon as the steering angle measurements are both received
    self.accurate_steer_angle_seen = False
    self.angle_offset = FirstOrderFilter(None, 60.0, DT_CTRL, initialized=False)

    self.eps_state_signal = "LTA_STATE" if self.CP.steerControlType == SteerControlType.angle else "LKA_STATE"
    self.eps_active = False

    self.lkas_button = 0
    self.lda_lines = False
    self.lda_nanos = 0
    self.distance_button = 0

    self.pcm_follow_distance = 0

    self.acc_type = 1
    self.lkas_hud = {}
    self.gvc = 0.0
    self.secoc_synchronization = None

    # zss
    if self.CP.flags & ToyotaFlags.ZSS.value:
      from opendbc.car.toyota.zss import ZSS
      self.zss = ZSS(CP.flags)
    else:
      self.zss = None

    self.experimental_mode_via_wheel = self.CP.experimentalModeViaWheel

    self.frame = 0

    # Toyota drive mode link
    self.signals_checked = False
    self.sport_signal_seen = False
    self.eco_signal_seen = False
    self.accel_profile = None
    self.prev_accel_profile = None
    self.toyota_drive_mode = self.CP.flags & ToyotaFlags.DRIVE_MODE.value

    # AleSato's automatic brakehold
    self.AutomaticBrakeHold = self.CP.flags & ToyotaFlags.AUTO_BRAKE_HOLD.value
    self.time_to_brakehold = 100 * 1   # 1 seconds stopped to activate
    self.GearShifter = structs.CarState.GearShifter # avoid Rear and Park gears
    self.stock_aeb = {}
    self.brakehold_condition_satisfied = False
    self.brakehold_condition_counter = 0
    self.reset_brakehold = False
    self.slope_angle = 0.0
    self.brakehold_on_press = bool(self.CP.flags & ToyotaFlags.BRAKE_HOLD_ON_PRESS.value)
    self.brakehold_guarded = bool(self.CP.flags & ToyotaFlags.BRAKE_HOLD_GUARDED.value)
    self.brakehold_active = False
    self.brakehold_manoeuvring = True
    self.brakehold_openpilot_stop = False
    self.brakehold_forces = deque(maxlen=BRAKEHOLD_PRESS_FRAMES)
    self.brakehold_frames_released = 0

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()
    cp_acc = cp_cam if self.CP.carFingerprint in (TSS2_CAR - RADAR_ACC_CAR) else cp

    if not self.CP.flags & ToyotaFlags.SECOC.value:
      self.gvc = cp.vl["VSC1S07"]["GVC"]
    if not (self.CP.flags & ToyotaFlags.SECOC.value):
      self.pcm_accel_net = cp.vl["PCM_CRUISE"]["NEUTRAL_FORCE"] / self.CP.mass

    ret.doorOpen = any([cp.vl["BODY_CONTROL_STATE"]["DOOR_OPEN_FL"], cp.vl["BODY_CONTROL_STATE"]["DOOR_OPEN_FR"],
                        cp.vl["BODY_CONTROL_STATE"]["DOOR_OPEN_RL"], cp.vl["BODY_CONTROL_STATE"]["DOOR_OPEN_RR"]])
    ret.seatbeltUnlatched = cp.vl["BODY_CONTROL_STATE"]["SEATBELT_DRIVER_UNLATCHED"] != 0
    ret.parkingBrake = cp.vl["BODY_CONTROL_STATE"]["PARKING_BRAKE"] == 1
    ret.meterDimmed = cp.vl["BODY_CONTROL_STATE"]["METER_DIMMED"] == 1
    ret.meterBrightness = min(int(cp.vl["BODY_CONTROL_STATE_2"]["METER_SLIDER_BRIGHTNESS_PCT"]), 100)

    ret.brakePressed = cp.vl["BRAKE_MODULE"]["BRAKE_PRESSED"] != 0
    #ret.brakeHoldActive = cp.vl["ESP_CONTROL"]["BRAKE_HOLD_ACTIVE"] == 1

    if self.CP.flags & ToyotaFlags.SECOC.value:
      self.secoc_synchronization = copy.copy(cp.vl["SECOC_SYNCHRONIZATION"])
      ret.gasPressed = cp.vl["GAS_PEDAL"]["GAS_PEDAL_USER"] > 0
      can_gear = int(cp.vl["GEAR_PACKET_HYBRID"]["GEAR"])
    else:
      ret.gasPressed = cp.vl["PCM_CRUISE"]["GAS_RELEASED"] == 0  # TODO: these also have GAS_PEDAL, come back and unify
      can_gear = int(cp.vl["GEAR_PACKET"]["GEAR"])
      if not self.CP.enableDsu and not self.CP.flags & ToyotaFlags.DISABLE_RADAR.value:
        ret.stockAeb = bool(cp_acc.vl["PRE_COLLISION"]["PRECOLLISION_ACTIVE"] and cp_acc.vl["PRE_COLLISION"]["FORCE"] < -1e-5)

    if self.toyota_drive_mode:
      # Determine sport signal based on car model
      sport_signal = 'SPORT_ON_2' if self.CP.carFingerprint in (CAR.TOYOTA_RAV4_TSS2, CAR.LEXUS_ES_TSS2, CAR.TOYOTA_HIGHLANDER_TSS2) else 'SPORT_ON'

      # Check signals once
      if not self.signals_checked:
        self.signals_checked = True

        # Try to detect sport mode signal, handle missing signal with a fallback
        try:
          sport_mode = cp.vl["GEAR_PACKET"][sport_signal]
          self.sport_signal_seen = True
        except KeyError:
          sport_mode = 0
          self.sport_signal_seen = False

        # Try to detect eco mode signal, handle missing signal with a fallback
        try:
          eco_mode = cp.vl["GEAR_PACKET"]['ECON_ON']
          self.eco_signal_seen = True
        except KeyError:
          eco_mode = 0
          self.eco_signal_seen = False
      else:
        # Always re-check the signals to account for mode changes
        sport_mode = cp.vl["GEAR_PACKET"][sport_signal] if self.sport_signal_seen else 0
        eco_mode = cp.vl["GEAR_PACKET"]['ECON_ON'] if self.eco_signal_seen else 0

      # Set acceleration profile based on detected modes, with sport mode having higher priority
      if sport_mode == 1:
        self.accel_profile = AccelPersonality.sport
      elif eco_mode == 1:
        self.accel_profile = AccelPersonality.eco
      else:
        self.accel_profile = AccelPersonality.normal

      ret.accelProfile = self.accel_profile

    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_FL"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_FR"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_RL"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_RR"],
    )

    if self.CP.carFingerprint == CAR.TOYOTA_PRIUS_V:
      ret.vEgoCluster = ret.vEgo * 1.08987654321
    else:
      ret.vEgoCluster = ret.vEgo * 1.015  # minimum of all the cars

    ret.standstill = abs(ret.vEgoRaw) < 1e-3

    ret.steeringAngleDeg = cp.vl["STEER_ANGLE_SENSOR"]["STEER_ANGLE"] + cp.vl["STEER_ANGLE_SENSOR"]["STEER_FRACTION"]
    ret.steeringRateDeg = cp.vl["STEER_ANGLE_SENSOR"]["STEER_RATE"]
    torque_sensor_angle_deg = cp.vl["STEER_TORQUE_SENSOR"]["STEER_ANGLE"]

    if self.zss is not None:
      self.zss.set_values(can_parsers[Bus.zss])
      if self.CP.carFingerprint in UNSUPPORTED_DSU_CAR:
        main_on = cp.vl["DSU_CRUISE"]["MAIN_ON"] != 0
      else:
        main_on = cp.vl["PCM_CRUISE_2"]["MAIN_ON"] != 0
      ret.steeringAngleDeg = self.zss.get_steering_angle_deg(main_on, cp.vl["PCM_CRUISE"]["CRUISE_ACTIVE"], ret.steeringAngleDeg)

    # On some cars, the angle measurement is non-zero while initializing
    if abs(torque_sensor_angle_deg) > 1e-3 and not bool(cp.vl["STEER_TORQUE_SENSOR"]["STEER_ANGLE_INITIALIZING"]):
      self.accurate_steer_angle_seen = True

    if self.accurate_steer_angle_seen:
      # Offset seems to be invalid for large steering angles and high angle rates
      if abs(ret.steeringAngleDeg) < 90 and abs(ret.steeringRateDeg) < 100 and cp.can_valid:
        self.angle_offset.update(torque_sensor_angle_deg - ret.steeringAngleDeg)

      if self.angle_offset.initialized:
        ret.steeringAngleOffsetDeg = self.angle_offset.x
        ret.steeringAngleDeg = torque_sensor_angle_deg - self.angle_offset.x

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))
    ret.leftBlinker = cp.vl["BLINKERS_STATE"]["TURN_SIGNALS"] == 1
    ret.rightBlinker = cp.vl["BLINKERS_STATE"]["TURN_SIGNALS"] == 2

    ret.steeringTorque = cp.vl["STEER_TORQUE_SENSOR"]["STEER_TORQUE_DRIVER"]
    ret.steeringTorqueEps = cp.vl["STEER_TORQUE_SENSOR"]["STEER_TORQUE_EPS"] * self.eps_torque_scale
    # we could use the override bit from dbc, but it's triggered at too high torque values
    ret.steeringPressed = abs(ret.steeringTorque) > STEER_THRESHOLD

    # brake lights
    ret.brakeLights = bool(cp.vl["ESP_CONTROL"]['BRAKE_LIGHTS_ACC'] or cp.vl["BRAKE_MODULE"]["BRAKE_PRESSED"] != 0)

    # Check EPS LKA/LTA fault status
    ret.steerFaultTemporary = cp.vl["EPS_STATUS"]["LKA_STATE"] in TEMP_STEER_FAULTS
    ret.steerFaultPermanent = cp.vl["EPS_STATUS"]["LKA_STATE"] in PERM_STEER_FAULTS
    self.eps_active = cp.vl["EPS_STATUS"][self.eps_state_signal] == EPS_ACTIVE

    if self.CP.steerControlType == SteerControlType.angle:
      ret.steerFaultTemporary = ret.steerFaultTemporary or cp.vl["EPS_STATUS"]["LTA_STATE"] in TEMP_STEER_FAULTS
      ret.steerFaultPermanent = ret.steerFaultPermanent or cp.vl["EPS_STATUS"]["LTA_STATE"] in PERM_STEER_FAULTS

      # Lane Tracing Assist control is unavailable (EPS_STATUS->LTA_STATE=0) until
      # the more accurate angle sensor signal is initialized
      ret.vehicleSensorsInvalid = not self.accurate_steer_angle_seen

    if self.CP.carFingerprint in UNSUPPORTED_DSU_CAR:
      # TODO: find the bit likely in DSU_CRUISE that describes an ACC fault. one may also exist in CLUTCH
      ret.cruiseState.available = cp.vl["DSU_CRUISE"]["MAIN_ON"] != 0
      ret.cruiseState.speed = cp.vl["DSU_CRUISE"]["SET_SPEED"] * CV.KPH_TO_MS
      cluster_set_speed = cp.vl["PCM_CRUISE_ALT"]["UI_SET_SPEED"]
    else:
      ret.accFaulted = cp.vl["PCM_CRUISE_2"]["ACC_FAULTED"] != 0
      ret.carFaultedNonCritical = cp.vl["PCM_CRUISE_SM"]["TEMP_ACC_FAULTED"] != 0
      ret.cruiseState.available = cp.vl["PCM_CRUISE_2"]["MAIN_ON"] != 0
      ret.cruiseState.speed = cp.vl["PCM_CRUISE_2"]["SET_SPEED"] * CV.KPH_TO_MS
      cluster_set_speed = cp.vl["PCM_CRUISE_SM"]["UI_SET_SPEED"]

    # UI_SET_SPEED is always non-zero when main is on, hide until first enable
    is_metric = cp.vl["BODY_CONTROL_STATE_2"]["UNITS"] in (1, 2)
    if ret.cruiseState.speed != 0:
      conversion_factor = CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS
      ret.cruiseState.speedCluster = cluster_set_speed * conversion_factor

    if self.CP.carFingerprint in TSS2_CAR and not self.CP.flags & ToyotaFlags.DISABLE_RADAR.value:
      if not (self.CP.flags & ToyotaFlags.SMART_DSU.value):
        self.acc_type = cp_acc.vl["ACC_CONTROL"]["ACC_TYPE"]
      ret.stockFcw = bool(cp_acc.vl["PCS_HUD"]["FCW"])

    # some TSS2 cars have low speed lockout permanently set, so ignore on those cars
    # these cars are identified by an ACC_TYPE value of 2.
    # TODO: it is possible to avoid the lockout and gain stop and go if you
    # send your own ACC_CONTROL msg on startup with ACC_TYPE set to 1
    if (self.CP.carFingerprint not in TSS2_CAR and self.CP.carFingerprint not in UNSUPPORTED_DSU_CAR) or \
       (self.CP.carFingerprint in TSS2_CAR and self.acc_type == 1):
      if self.CP.openpilotLongitudinalControl:
        ret.accFaulted = ret.accFaulted or cp.vl["PCM_CRUISE_2"]["LOW_SPEED_LOCKOUT"] == 2

    self.pcm_acc_status = cp.vl["PCM_CRUISE"]["CRUISE_STATE"]
    if self.CP.carFingerprint not in (NO_STOP_TIMER_CAR - TSS2_CAR):
      # ignore standstill state in certain vehicles, since pcm allows to restart with just an acceleration request
      ret.cruiseState.standstill = self.pcm_acc_status == 7
    ret.cruiseState.enabled = bool(cp.vl["PCM_CRUISE"]["CRUISE_ACTIVE"])
    ret.cruiseState.nonAdaptive = self.pcm_acc_status in (1, 2, 3, 4, 5, 6)

    ret.genericToggle = bool(cp.vl["LIGHT_STALK"]["AUTO_HIGH_BEAM"])
    ret.espDisabled = cp.vl["ESP_CONTROL"]["TC_DISABLED"] != 0

    if self.CP.enableBsm:
      ret.leftBlindspot = (cp.vl["BSM"]["L_ADJACENT"] == 1) or (cp.vl["BSM"]["L_APPROACHING"] == 1)
      ret.rightBlindspot = (cp.vl["BSM"]["R_ADJACENT"] == 1) or (cp.vl["BSM"]["R_APPROACHING"] == 1)

    if self.CP.carFingerprint != CAR.TOYOTA_PRIUS_V:
      self.lkas_hud = copy.copy(cp_cam.vl["LKAS_HUD"])

    if self.CP.carFingerprint not in UNSUPPORTED_DSU_CAR:
      self.pcm_follow_distance = cp.vl["PCM_CRUISE_2"]["PCM_FOLLOW_DISTANCE"]

    buttonEvents = []
    if self.CP.carFingerprint in TSS2_CAR or (self.CP.flags & ToyotaFlags.SMART_DSU and not self.CP.flags & ToyotaFlags.RADAR_FILTER):
      if self.CP.carFingerprint != CAR.TOYOTA_PRIUS_V:
        # lkas button is wired to the camera
        prev_lkas_button = self.lkas_button
        self.lkas_button = cp_cam.vl["LKAS_HUD"]["LDA_ON_MESSAGE"]

      # The message only comes when the press turns the lane departure alert of the car on, and rests back at 0 after a few seconds
      lkas_pressed = self.lkas_button != 0 and self.lkas_button != prev_lkas_button

      if self.CP.carFingerprint in TSS2_CAR:
        # A press that turns it off only takes the lane lines away
        hud = cp_cam.vl["LKAS_HUD"]
        prev_lda_lines, prev_lda_nanos = self.lda_lines, self.lda_nanos
        self.lda_lines = hud["LEFT_LINE"] != 0 or hud["RIGHT_LINE"] != 0
        self.lda_nanos = cp_cam.ts_nanos["LKAS_HUD"]["LEFT_LINE"]
        if prev_lda_lines and not self.lda_lines:
          # LDW_EXIST is always set, unless the message is empty
          camera_lost = self.lda_nanos - prev_lda_nanos > LDA_MAX_GAP or hud["LDW_EXIST"] == 0
          if not camera_lost and not any(hud[fault] for fault in LDA_FAULTS):
            lkas_pressed = True

      if lkas_pressed:
        buttonEvents.extend(create_button_events(1, 0, {1: ButtonType.lkas}) +
                            create_button_events(0, 1, {1: ButtonType.lkas}))

      if self.CP.carFingerprint not in (RADAR_ACC_CAR | SECOC_CAR):
        # distance button is wired to the ACC module (camera or radar)
        prev_distance_button = self.distance_button
        if self.CP.carFingerprint in TSS2_CAR:
          self.distance_button = cp_acc.vl["ACC_CONTROL"]["DISTANCE"]
        else:
          self.distance_button = cp.vl["SDSU"]["FD_BUTTON"]

        buttonEvents += create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise})

    ret.engineState = self.get_engine_state(cp)
    ret.steeringWheelCar = True if self.CP.brand == "toyota" else False

    ret.buttonEvents = buttonEvents

    # Automatic BrakeHold
    if self.AutomaticBrakeHold and self.CP.carFingerprint in (TSS2_CAR - RADAR_ACC_CAR) \
       and (self.CP.flags & ToyotaFlags.HYBRID.value) and not (self.CP.flags & ToyotaFlags.SECOC.value):
      self.stock_aeb = copy.copy(cp_cam.vl["PRE_COLLISION_2"])
      self.brakehold_condition_satisfied = ret.standstill and ret.cruiseState.available and not ret.gasPressed and not \
                                           ret.cruiseState.enabled and (ret.gearShifter not in (self.GearShifter.reverse,
                                           self.GearShifter.park))
      self.slope_angle = cp.vl["VSC1S07"]["ASLP"] # filtered pitch estimate from the car, negative is a downward slope
      if self.brakehold_on_press or self.brakehold_guarded:
        ret.brakeholdGovernor = self.update_guarded_brakehold(cp, ret)
      elif self.brakehold_condition_satisfied and self.slope_angle > -3:
        if self.brakehold_condition_counter > self.time_to_brakehold and not self.reset_brakehold:
          ret.brakeholdGovernor = True
        else:
          ret.brakeholdGovernor = False

        self.brakehold_condition_counter += 1
      else:
        ret.brakeholdGovernor = False
        self.reset_brakehold = False
        self.brakehold_condition_counter = 0

    self.frame += 1
    return ret

  @staticmethod
  def get_engine_state(cp):
    # only for the statistics of a trip, so a car that doesn't send it, or stops sending it, isn't an error
    engine_nanos = cp.ts_nanos["ENGINE_RPM"]["ENGINE_RUNNING"]
    if engine_nanos == 0 or cp.ts_nanos["WHEEL_SPEEDS"]["WHEEL_SPEED_FL"] - engine_nanos > ENGINE_STATE_MAX_AGE:
      return structs.CarState.EngineState.unknown
    running = cp.vl["ENGINE_RPM"]["ENGINE_RUNNING"] != 0
    return structs.CarState.EngineState.running if running else structs.CarState.EngineState.off

  def update_guarded_brakehold(self, cp, ret) -> bool:
    brake_force = cp.vl["BRAKE"]["BRAKE_FORCE"] if self.brakehold_on_press else 0.

    if ret.gearShifter in (self.GearShifter.reverse, self.GearShifter.park):
      self.brakehold_manoeuvring = True
    elif ret.vEgoRaw > BRAKEHOLD_REARM_SPEED or ret.cruiseState.enabled:
      self.brakehold_manoeuvring = False

    # openpilot brought the car to this stop: take over from it even if the driver never touches the brake
    if not ret.standstill:
      self.brakehold_openpilot_stop = False
    elif ret.cruiseState.enabled:
      self.brakehold_openpilot_stop = True

    if self.brakehold_condition_satisfied and self.slope_angle > -3:
      # pressing the brake again lets go until the car has moved. the driver's foot is on the brake at that moment
      if self.brakehold_active and ret.brakePressed and self.brakehold_frames_released >= BRAKEHOLD_RELEASE_FRAMES:
        self.reset_brakehold = True

      if ret.brakePressed:
        self.brakehold_forces.append(brake_force)
      else:
        self.brakehold_forces.clear()

      stopped_long_enough = self.brakehold_condition_counter > self.time_to_brakehold
      if self.reset_brakehold:
        self.brakehold_active = False
      elif self.brakehold_openpilot_stop:
        self.brakehold_active |= stopped_long_enough
      elif self.brakehold_on_press:
        self.brakehold_active |= ret.brakePressed and brake_force - min(self.brakehold_forces) > BRAKEHOLD_PRESS_FORCE
      else:
        self.brakehold_active |= stopped_long_enough and ret.brakePressed and not self.brakehold_manoeuvring

      self.brakehold_condition_counter += 1
    else:
      self.brakehold_active = False
      self.reset_brakehold = False
      self.brakehold_condition_counter = 0
      self.brakehold_forces.clear()
    self.brakehold_frames_released = 0 if ret.brakePressed else self.brakehold_frames_released + 1
    return self.brakehold_active

  @staticmethod
  def get_can_parsers(CP):
    pt_messages = [
      ("BLINKERS_STATE", float('nan')),
      ("ENGINE_RPM", float('nan')),
    ]

    if CP.flags & ToyotaFlags.BRAKE_HOLD_ON_PRESS:
      # a car that doesn't send this never holds, instead of having a CAN error. asking for it from the start also matters:
      # otherwise the first value is 0, and the one after it looks like a hard press
      pt_messages.append(("BRAKE", float('nan')))

    parsers = {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }

    if CP.flags & ToyotaFlags.ZSS:
      parsers[Bus.zss] = CANParser("toyota_zss", [("SECONDARY_STEER_ANGLE", 0)], 0)

    return parsers
