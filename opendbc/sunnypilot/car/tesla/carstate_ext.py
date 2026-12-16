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


# Read without making them required: missing or stale, they never trip a CAN error (counters not checked)
PASSIVE_MESSAGES = {
  Bus.party: ("ESP_wheelSpeeds",),
  Bus.ap_party: ("DAS_road",),
  Bus.adas: ("ID252BMS_powerAvailable", "DAS_bodyControls", "APP_VC_infoMessage", "DI_chassisControlStatus",
             "APP_pedestrianDetection", "ID309GPSLatLong"),
}


def passive_parser(dbc_name: str, bus_name: StrEnum, bus: int) -> CANParser:
  names = PASSIVE_MESSAGES[bus_name]
  cp = CANParser(dbc_name, [(name, float("nan")) for name in names], bus)
  for name in names:
    cp.message_states[cp.dbc.name_to_msg[name].address].ignore_counter = True
  return cp


HOLD_NS = 1e9  # DAS_road values are held this long across dropouts
FRESH_NS = 5e8  # a frame older than this is stale
LIGHT_COLORS = (1, 2, 3)  # red, green, yellow
STOP_SIGN_TYPES = (2, 14)  # stop sign, all-way stop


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
    self.update_traffic_control(ret.vEgo, ret_sp, cp_ap_party)

    # wheelspin: rears faster than the fronts (in a turn the fronts run faster)
    w = cp_party.vl["ESP_wheelSpeeds"]
    ret_sp.rearSlip = (w["ESP_wheelSpeedReL"] + w["ESP_wheelSpeedReR"] - w["ESP_wheelSpeedFrL"] - w["ESP_wheelSpeedFrR"]) * CV.KPH_TO_MS / 2

    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)
    speed_limit = cp_ap_party.vl["DAS_status"]["DAS_fusedSpeedLimit"]
    if self.can_define.dv["DAS_status"]["DAS_fusedSpeedLimit"].get(int(speed_limit), None) in ["NONE", "UNKNOWN_SNA"]:
      ret_sp.speedLimit = 0
    else:
      if speed_units == "KPH":
        ret_sp.speedLimit = speed_limit * CV.KPH_TO_MS
      elif speed_units == "MPH":
        ret_sp.speedLimit = speed_limit * CV.MPH_TO_MS

  def update_traffic_control(self, v_ego: float, ret_sp: structs.CarStateSP, cp) -> None:
    # DAS_road (AP side, sent only near intersections): light, stop line (255 = none) and control type, from map, vision or
    # both (a sign hidden by a truck still counts). Values keep their frame time, are held 1 s across dropouts, and the
    # distance is dead-reckoned from that frame.
    road, now = cp.vl["DAS_road"], cp._last_update_nanos
    ts = cp.ts_nanos["DAS_road"]["DAS_trafficLightColor"]
    if road["DAS_stopLineDist"] < 255 and now - ts < FRESH_NS:
      light = int(road["DAS_trafficLightColor"])
      if light in LIGHT_COLORS:
        self.tl = (light, ts)
      # a stop sign with no stop line seen yet runs on map distance, which runs long (30 m seen): plan 40% of it beyond 10 m
      # (<= 30 m) closer. A distance > 3 m further than the held one within 0.5 s is noise (it alternates near the line).
      d, kind = float(road["DAS_stopLineDist"]), int(road["DAS_trafficControlType"])
      if kind in STOP_SIGN_TYPES and not road["DAS_stopLineVision"]:
        d -= min(0.4 * max(d - 10.0, 0.0), 30.0)
      if self.line is None or ts - self.line[1] > FRESH_NS or d < self.line_dist(ts, v_ego) + 3.0:
        self.line = (d, ts, kind)
      # a sign type held through a brief other type (one T-junction frame) stays a sign
      if kind in STOP_SIGN_TYPES:
        self.ss_since, self.ss_last = self.ss_since or ts, ts
      elif ts - self.ss_last > HOLD_NS:
        self.ss_since = 0
    if self.line is not None and now - self.line[1] < HOLD_NS:
      ret_sp.stopLineDist = max(self.line_dist(now, v_ego), 0.0)
      ret_sp.trafficLight = self.tl[0] if self.tl is not None and now - self.tl[1] < HOLD_NS else 0
      ret_sp.stopSign = bool(self.ss_since) and self.line[1] - self.ss_since >= HOLD_NS
      ret_sp.controlType = self.line[2]
    else:
      self.ss_since = 0

  def line_dist(self, t: int, v_ego: float) -> float:
    # held stop line distance, dead-reckoned to time t (ns)
    return self.line[0] - v_ego * (t - self.line[1]) * 1e-9

  @staticmethod
  def update_vehicle_bus(ret_sp: structs.CarStateSP, cp) -> None:
    ret_sp.regenPowerKw = float(cp.vl["ID252BMS_powerAvailable"]["BMS_maxRegenPower"])
    ret_sp.wiperSpeed = int(cp.vl["DAS_bodyControls"]["DAS_wiperSpeed"])
    # wet road: vision wet-road tag (1 = active) or the drive unit's slippery-surface flag
    ret_sp.wetRoad = (cp.vl["APP_VC_infoMessage"]["APP_sceneTagWetRoad"] == 1 or
                      cp.vl["DI_chassisControlStatus"]["DI_slipperySurfaceOnUI"] == 1)
    # pedestrian within 12 m ahead and 3 m either side (12.4 = none)
    ped = cp.vl["APP_pedestrianDetection"]
    ret_sp.pedestrianAhead = bool(ped["APP_pedestrianDetectedFrontMain"]) and 0.0 < ped["APP_closestPedestrian1dX"] < 12.0 and \
      abs(ped["APP_closestPedestrian1dY"]) < 3.0
    # the car's own GPS fix (1 Hz) and the age of its frame
    gps = cp.vl["ID309GPSLatLong"]
    ret_sp.carLatitude, ret_sp.carLongitude = gps["GPS_latitude"], gps["GPS_longitude"]
    ret_sp.carGpsAge = (cp._last_update_nanos - cp.ts_nanos["ID309GPSLatLong"]["GPS_latitude"]) * 1e-9

  @staticmethod
  def get_parser(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> dict[StrEnum, CANParser]:
    messages = {}

    if CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS:
      messages[Bus.adas] = passive_parser(DBC[CP.carFingerprint][Bus.adas], Bus.adas, CANBUS.vehicle)

    return messages
