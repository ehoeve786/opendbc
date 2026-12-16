"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import StrEnum

from opendbc.car import Bus, create_button_events, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import DBC, CANBUS
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type


def passive(cp: CANParser, name: str) -> dict[str, float]:
  # read a message without making it required: missing or stale, it never trips a CAN error (counters not checked)
  if name not in cp.vl:
    cp._add_message(name, float("nan"))
    cp.message_states[cp.dbc.name_to_msg[name].address].ignore_counter = True
  return cp.vl[name]


class CarStateExt:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.active_touch_points = 0
    self.tl = self.line = None  # DAS_road: (light, frame ns) and (stop line m, frame ns, control type)
    self.ss_since = self.ss_last = 0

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

      self.update_vehicle_bus(ret_sp, cp_adas)
    cp_party = can_parsers[Bus.party]

    cp_ap_party = can_parsers[Bus.ap_party]
    self.update_traffic_control(ret, ret_sp, cp_ap_party)

    # wheelspin: rears faster than the fronts (in a turn the fronts run faster)
    w = passive(cp_party, "ESP_wheelSpeeds")
    ret_sp.rearSlip = (w["ESP_wheelSpeedReL"] + w["ESP_wheelSpeedReR"] - w["ESP_wheelSpeedFrL"] - w["ESP_wheelSpeedFrR"]) / 7.2

    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)
    speed_limit = cp_ap_party.vl["DAS_status"]["DAS_fusedSpeedLimit"]
    if self.can_define.dv["DAS_status"]["DAS_fusedSpeedLimit"].get(int(speed_limit), None) in ["NONE", "UNKNOWN_SNA"]:
      ret_sp.speedLimit = 0
    else:
      if speed_units == "KPH":
        ret_sp.speedLimit = speed_limit * CV.KPH_TO_MS
      elif speed_units == "MPH":
        ret_sp.speedLimit = speed_limit * CV.MPH_TO_MS

  def update_traffic_control(self, ret: structs.CarState, ret_sp: structs.CarStateSP, cp) -> None:
    # DAS_road (AP side, sent only near intersections): light, stop line (255 = none) and control type, from map, vision or
    # both (a sign hidden by a truck still counts). Values keep their frame time, are held 1 s across dropouts, and the
    # distance is dead-reckoned from that frame.
    road, now = passive(cp, "DAS_road"), cp._last_update_nanos
    ts = cp.ts_nanos["DAS_road"]["DAS_trafficLightColor"]
    if road["DAS_stopLineDist"] < 255 and now - ts < 5e8:
      light = int(road["DAS_trafficLightColor"]) & 7
      if light in (1, 2, 3):
        self.tl = (light, ts)
      # a stop sign with no stop line seen yet runs on map distance, which runs long (30 m seen): plan 40% of it beyond 10 m
      # (<= 30 m) closer. A distance > 3 m further than the held one within 0.5 s is noise (it alternates near the line).
      d, kind = float(road["DAS_stopLineDist"]), int(road["DAS_trafficControlType"])
      if kind in (2, 14) and not road["DAS_stopLineVision"]:
        d -= min(0.4 * max(d - 10.0, 0.0), 30.0)
      if self.line is None or ts - self.line[1] > 5e8 or d < self.line[0] - ret.vEgo * (ts - self.line[1]) * 1e-9 + 3.0:
        self.line = (d, ts, kind)
      # a sign type held through a brief other type (one T-junction frame) stays a sign
      if kind in (2, 14):
        self.ss_since, self.ss_last = self.ss_since or ts, ts
      elif ts - self.ss_last > 1e9:
        self.ss_since = 0
    if self.line is not None and now - self.line[1] < 1e9:
      ret_sp.stopLineDist = max(self.line[0] - ret.vEgo * (now - self.line[1]) * 1e-9, 0.0)
      ret_sp.trafficLight = self.tl[0] if self.tl is not None and now - self.tl[1] < 1e9 else 0
      ret_sp.stopSign = bool(self.ss_since) and self.line[1] - self.ss_since >= 1e9
      ret_sp.controlType = self.line[2]
    else:
      self.ss_since = 0

  @staticmethod
  def update_vehicle_bus(ret_sp: structs.CarStateSP, cp) -> None:
    ret_sp.regenPowerKw = float(passive(cp, "ID252BMS_powerAvailable")["BMS_maxRegenPower"])
    ret_sp.wiperSpeed = int(passive(cp, "DAS_bodyControls")["DAS_wiperSpeed"])
    # wet road: vision wet-road tag (1 = active) or the drive unit's slippery-surface flag
    ret_sp.wetRoad = (passive(cp, "APP_VC_infoMessage")["APP_sceneTagWetRoad"] == 1 or
                      passive(cp, "DI_chassisControlStatus")["DI_slipperySurfaceOnUI"] == 1)
    # pedestrian within 12 m ahead and 3 m either side (12.4 = none)
    ped = passive(cp, "APP_pedestrianDetection")
    ret_sp.pedestrianAhead = bool(ped["APP_pedestrianDetectedFrontMain"]) and 0.0 < ped["APP_closestPedestrian1dX"] < 12.0 and \
      abs(ped["APP_closestPedestrian1dY"]) < 3.0
    # the car's own GPS fix (1 Hz) and the age of its frame
    gps = passive(cp, "ID309GPSLatLong")
    ret_sp.carLatitude, ret_sp.carLongitude = gps["GPS_latitude"], gps["GPS_longitude"]
    ret_sp.carGpsAge = (cp._last_update_nanos - cp.ts_nanos["ID309GPSLatLong"]["GPS_latitude"]) * 1e-9

  @staticmethod
  def get_parser(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> dict[StrEnum, CANParser]:
    messages = {}

    if CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS:
      messages[Bus.adas] = CANParser(DBC[CP.carFingerprint][Bus.adas], [], CANBUS.vehicle)

    return messages
