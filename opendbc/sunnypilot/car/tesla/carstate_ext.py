"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Tesla HW1 additions ported from P6g9YHK6/SunnyPilot-TeslaHW1 (MIT):
- the car's own GPS (MCU_locationStatus) into CarStateSP, for navigation without a modem
- the follow distance dial (STW_ACTN_RQ.DTR_Dist_Rq) into CarStateSP
- blind spots from the ultrasonic parking sensors on Model S HW1

All read-only: nothing here is sent to the car.
"""
import math
from enum import StrEnum

from opendbc.car import Bus, create_button_events, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CAR, DBC, CANBUS
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type

FOLLOW_DISTANCE = {0: 1, 33: 2, 66: 3, 100: 4, 133: 5, 166: 6, 200: 7}  # STW_ACTN_RQ.DTR_Dist_Rq, 255 is SNA

HW1_CARS = (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1)
CAR_GPS_MAX_AGE_S = 3.  # both messages arrive at about 1Hz

# Blind spots from the ultrasonic parking sensors (PARK_sdiFront/PARK_sdiRear, 25Hz, cm, 500 = nothing, 511 = off).
# Only the side facing sensors keep reading at speed, these are the ones used. Checked on a Model S HW1 only.
BSM_CARS = (CAR.TESLA_MODEL_S_HW1,)
BSM_SENSORS = {
  "left": (("PARK_sdiFront", "PARK_sdiFrontLeftCorner"), ("PARK_sdiRear", "PARK_sdiRearLeftCorner"),
           ("PARK_sdiRear", "PARK_sdiRearLeft")),
  "right": (("PARK_sdiFront", "PARK_sdiFrontRightCorner"), ("PARK_sdiRear", "PARK_sdiRearRightCorner"),
            ("PARK_sdiRear", "PARK_sdiRearRight")),
}
BSM_MIN_CM, BSM_MAX_CM = 20, 300  # below 20 is not a real reading, 300 covers a car in the next lane
BSM_CONFIRM_FRAMES = 2  # new sensor frames in a row that must see something, so one bad echo does nothing
BSM_HOLD_S = 1.5  # keep the flag a little, the corner sensors don't see the middle of the car
BSM_MAX_AGE_S = 0.5  # older sensor frames count as nothing


class CarStateExt:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.active_touch_points = 0

    # blind spots, per side: last sensor frame time seen, close frames in a row, last time it was confirmed
    self.bsm_frame_ts = {side: 0 for side in BSM_SENSORS}
    self.bsm_close_frames = {side: 0 for side in BSM_SENSORS}
    self.bsm_seen_nanos = {side: 0 for side in BSM_SENSORS}

  def update_blind_spot(self, side: str, cp_chassis: CANParser) -> bool:
    now = cp_chassis._last_update_nanos
    frame_ts, close = 0, False
    for msg, sig in BSM_SENSORS[side]:
      ts = cp_chassis.ts_nanos[msg][sig]
      if ts == 0 or (now - ts) * 1e-9 > BSM_MAX_AGE_S:
        continue
      frame_ts = max(frame_ts, ts)
      close = close or BSM_MIN_CM <= cp_chassis.vl[msg][sig] <= BSM_MAX_CM

    if frame_ts == 0:  # no fresh sensor data, nothing is seen
      self.bsm_close_frames[side] = 0
    elif frame_ts != self.bsm_frame_ts[side]:
      self.bsm_frame_ts[side] = frame_ts
      self.bsm_close_frames[side] = self.bsm_close_frames[side] + 1 if close else 0

    if self.bsm_close_frames[side] >= BSM_CONFIRM_FRAMES:
      self.bsm_seen_nanos[side] = now
    seen = self.bsm_seen_nanos[side]
    return seen != 0 and (now - seen) * 1e-9 <= BSM_HOLD_S

  def update_blind_spots(self, ret: structs.CarState, cp_chassis: CANParser) -> None:
    ret.leftBlindspot = self.update_blind_spot("left", cp_chassis)
    ret.rightBlindspot = self.update_blind_spot("right", cp_chassis)

  @staticmethod
  def update_car_gps(ret_sp: structs.CarStateSP, cp_chassis: CANParser) -> None:
    now = cp_chassis._last_update_nanos
    position_ts = cp_chassis.ts_nanos["MCU_locationStatus"]["MCU_latitude"]
    if position_ts == 0 or (now - position_ts) * 1e-9 > CAR_GPS_MAX_AGE_S:
      return

    location = cp_chassis.vl["MCU_locationStatus"]
    latitude, longitude = location["MCU_latitude"], location["MCU_longitude"]
    if not (-90. <= latitude <= 90. and -180. <= longitude <= 180.) or (latitude == 0. and longitude == 0.):
      return

    ret_sp.carGpsValid = True
    ret_sp.carGpsLatitude = latitude
    ret_sp.carGpsLongitude = longitude
    ret_sp.carGpsAccuracy = location["MCU_gpsAccuracy"]

    heading_ts = cp_chassis.ts_nanos["UI_gpsVehicleSpeed"]["UI_gpsVehicleHeading"]
    heading_fresh = heading_ts != 0 and (now - heading_ts) * 1e-9 <= CAR_GPS_MAX_AGE_S
    ret_sp.carGpsBearing = cp_chassis.vl["UI_gpsVehicleSpeed"]["UI_gpsVehicleHeading"] if heading_fresh else -1.

  def update(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser]) -> None:
    if self.CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS:
      cp_adas = can_parsers[Bus.adas]

      prev_active_touch_points = self.active_touch_points
      self.active_touch_points = int(cp_adas.vl["UI_status2"]["UI_activeTouchPoints"])

      finger_count = None
      if self.CP_SP.flags & TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER:
        finger_count = 3
      elif self.CP_SP.flags & TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER:
        finger_count = 4
      elif self.CP_SP.flags & TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER:
        finger_count = 5

      if finger_count is not None:
        ret.buttonEvents = [*create_button_events(self.active_touch_points, prev_active_touch_points,
                                                  {finger_count: ButtonType.lkas})]
    cp_party = can_parsers[Bus.party]

    cp_ap_party = can_parsers[Bus.ap_party]

    try:
      # legacy platforms (Model S/X HW1-HW3) may not carry DI_state/DAS_status on the
      # party bus; skip speed-limit extraction instead of crashing carstate
      speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)
      speed_limit = cp_ap_party.vl["DAS_status"]["DAS_fusedSpeedLimit"]
      if self.can_define.dv["DAS_status"]["DAS_fusedSpeedLimit"].get(int(speed_limit), None) in ["NONE", "UNKNOWN_SNA"]:
        ret_sp.speedLimit = 0
      else:
        if speed_units == "KPH":
          ret_sp.speedLimit = speed_limit * CV.KPH_TO_MS
        elif speed_units == "MPH":
          ret_sp.speedLimit = speed_limit * CV.MPH_TO_MS
    except (AssertionError, KeyError):
      pass

    if self.CP.carFingerprint in HW1_CARS:
      cp_chassis = can_parsers[Bus.chassis]
      self.update_car_gps(ret_sp, cp_chassis)
      ret_sp.accFollowDistance = FOLLOW_DISTANCE.get(int(cp_chassis.vl["STW_ACTN_RQ"]["DTR_Dist_Rq"]), 0)
    if self.CP.carFingerprint in BSM_CARS:
      self.update_blind_spots(ret, can_parsers[Bus.chassis])

  @staticmethod
  def get_ap_party_messages(CP: structs.CarParams) -> list[tuple[str, float]]:
    # no alive check: only drives speed limit features, and must never cause a CAN error
    return [("AutopilotStatus", math.nan)] if CP.carFingerprint in HW1_CARS else []

  @staticmethod
  def get_chassis_messages(CP: structs.CarParams) -> list[tuple[str, float]]:
    # no alive check: these only drive map and blind spot features, and must never cause a CAN error
    messages = [("MCU_locationStatus", math.nan), ("UI_gpsVehicleSpeed", math.nan)] if CP.carFingerprint in HW1_CARS else []
    if CP.carFingerprint in BSM_CARS:
      messages += [("PARK_sdiFront", math.nan), ("PARK_sdiRear", math.nan)]
    return messages

  @staticmethod
  def get_parser(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> dict[StrEnum, CANParser]:
    messages = {}

    if CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS:
      messages[Bus.adas] = CANParser(DBC[CP.carFingerprint][Bus.adas], [], CANBUS.vehicle)

    return messages
