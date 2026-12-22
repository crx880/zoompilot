from openpilot.cereal import log, messaging
from opendbc.car import structs
from opendbc.car.chrysler.values import CAR
from opendbc.car.common.conversions import Conversions as CV
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.mads.helpers import set_car_specific_params
from openpilot.sunnypilot.selfdrive.car.tests.fakes import FakeParams

EventName = log.OnroadEvent.EventName
GearShifter = structs.CarState.GearShifter


def _car_state(gear, mph):
  CS = structs.CarState()
  CS.gearShifter = gear
  CS.vEgo = mph * CV.MPH_TO_MS
  CS.cruiseState.available = True
  return CS


def _car_state_sp():
  return messaging.new_message('carStateSP').carStateSP


def test_ram_dt_below_steer_speed_only_below_min_steer_speed():
  CP = structs.CarParams()
  CP.brand = 'chrysler'
  CP.carFingerprint = CAR.RAM_1500_5TH_GEN
  CP.minSteerSpeed = 0.5
  CP.minEnableSpeed = 14.5
  CP.openpilotLongitudinalControl = True
  CP.pcmCruise = False

  car_events = CarEvents(CP)
  car_events_sp = CarSpecificEventsSP(CP, structs.CarParamsSP(), FakeParams())
  CC = structs.CarControl()
  cs_prev = _car_state(GearShifter.park, 0.0)

  results = []
  for gear, mph in ((GearShifter.park, 0.0), (GearShifter.drive, 10.0),
                    (GearShifter.drive, 25.0), (GearShifter.drive, 35.0)):
    CS = _car_state(gear, mph)
    events = car_events.update(CS, cs_prev, CC)
    car_events_sp.update(CS, events, _car_state_sp())
    results.append(events.has(EventName.belowSteerSpeed))
    cs_prev = CS

  assert results == [True, False, False, False]


def test_ram_dt_lateral_param_overrides():
  CP = structs.CarParams()
  CP.brand = 'chrysler'
  CP.carFingerprint = CAR.RAM_1500_5TH_GEN
  CP.steerActuatorDelay = 0.2
  CP.maxLateralAccel = 2.0
  CP_SP = structs.CarParamsSP()
  set_car_specific_params(CP, CP_SP, FakeParams(RamDtSteerActuatorDelay=0.16, RamDtMaxLatAccel=1.9))
  assert abs(CP.steerActuatorDelay - 0.16) < 1e-6
  assert abs(CP.maxLateralAccel - 1.9) < 1e-6
