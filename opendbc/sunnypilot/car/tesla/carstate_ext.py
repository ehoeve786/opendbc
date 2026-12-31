"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import threading
import time
from enum import StrEnum

from opendbc.car import Bus, create_button_events, structs
from opendbc.can import CANDefine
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
             "APP_pedestrianDetection", "ID309GPSLatLong", "SCCM_leftStalk"),
}


def passive_parser(dbc_name: str, bus_name: StrEnum, bus: int) -> CANParser:
  names = PASSIVE_MESSAGES[bus_name]
  cp = CANParser(dbc_name, [(name, float("nan")) for name in names], bus)
  for name in names:
    cp.message_states[cp.dbc.name_to_msg[name].address].ignore_counter = True
  return cp


PASSIVE_FRESH_NS = 3e9  # the slowest of these comes once a second


def passive_vl(cp: CANParser, msg: str) -> dict[str, float]:
  # nothing else notices when a passive message stops, so it then reads 0 instead of its last values
  fresh = cp._last_update_nanos - max(cp.ts_nanos[msg].values()) < PASSIVE_FRESH_NS
  return cp.vl[msg] if fresh else dict.fromkeys(cp.vl[msg], 0.)


HOLD_NS = 1e9  # DAS_road values are held this long across dropouts
FRESH_NS = 5e8  # a frame older than this is stale
LIGHT_COLORS = (1, 2, 3)  # red, green, yellow
STOP_SIGN_TYPES = (2, 14)  # stop sign, all-way stop

# Chassis-bus frames the comma can't see, from the DashKit: dashkitd writes them to this FIFO as "F,<id>,<hex>" lines
DASHKIT_FIFO = '/tmp/dashkit_f'
DAS_LANES, DAS_CAR_LOG, DAS_AP_DEBUG, UI_MAP_SPEED, PARK_ASSIST = 0x239, 0x5D9, 0x247, 0x2F8, 0x34B
DASHKIT_FRAMES = (DAS_LANES, DAS_CAR_LOG, DAS_AP_DEBUG, UI_MAP_SPEED, PARK_ASSIST)
RAW_FRESH_NS = 2e9  # DAS_carLog's lead page repeats every ~1.7 s
CAR_LOG_FRESH_NS = 2.5e9
# auto lane change gate: DAS_autoLaneChangeState values that offer each side (only left / only right, both)
LC_OFFERED = ((6, 8), (7, 8))
LC_BSM_CLEAR_NS = 2e9
LC_NEAR_M = 15.0
LC_NEAR_CLEAR_NS = 3e9


if hasattr(time, 'CLOCK_BOOTTIME'):
  def boot_ns() -> int:
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)  # the CAN parser's clock (logMonoTime)
else:
  boot_ns = time.monotonic_ns


class DashKitFrames:
  """Latest DashKit frames by id, as (data as little-endian int, boot ns); 'lead' is DAS_carLog's lead / next-lane page."""
  frames: dict = {}
  reader: threading.Thread | None = None

  @classmethod
  def start(cls) -> None:
    if cls.reader is None:
      cls.reader = threading.Thread(target=cls.read, daemon=True)
      cls.reader.start()

  @classmethod
  def read(cls) -> None:
    # blocking reads in this thread only; no FIFO or no dashkitd: try again every second
    while True:
      try:
        with open(DASHKIT_FIFO, 'rb') as f:
          while line := f.readline(64):  # a frame line is under 30 bytes: never buffer an endless one
            cls.parse(line)
      except OSError:
        pass
      time.sleep(1.0)

  @classmethod
  def parse(cls, line: bytes, t: int | None = None) -> None:
    p = line.strip().split(b',')
    if len(p) != 3 or p[0] != b'F' or len(p[2]) > 16:
      return
    try:
      k, v = int(p[1], 16), int.from_bytes(bytes.fromhex(p[2].decode()), 'little')
    except ValueError:
      return
    if k not in DASHKIT_FRAMES or (k in (DAS_LANES, DAS_CAR_LOG) and len(p[2]) != 16):  # not ours, or a cut line
      return
    t = boot_ns() if t is None else t
    cls.frames[k] = (v, t)
    if k == DAS_CAR_LOG and v & 15 == 4:
      cls.frames['lead'] = (v, t)

  @classmethod
  def get(cls, k, now: int, fresh_ns: float):
    f = cls.frames.get(k)
    return f[0] if f is not None and now - f[1] < fresh_ns else None


class CarStateExt:
  can_define: CANDefine

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.active_touch_points = 0
    self.tl = self.line = None  # DAS_road: (light, frame ns) and (stop line m, frame ns, control type)
    self.ss_since = self.ss_last = 0
    self.bsm_t, self.near_t = [0, 0], [0, 0]  # last blind spot warning / DAS_carLog car near, per side (ns)
    self.dashkit_seen = False  # the lane change gate applies once DashKit frames have come
    # turn signals
    self.body_controls: dict[str, float] = {}
    self.body_controls_ts = 0
    self.body_controls_fresh = False
    self.turn_stalk: int | None = None  # 0 at rest, None when stale
    self.turn_signal_side = self.turn_signal_status = 0

  def update_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP,
                 can_parsers: dict[StrEnum, CANParser]) -> list[structs.CarState.ButtonEvent]:
    button_events: list[structs.CarState.ButtonEvent] = []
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
        button_events = create_button_events(self.active_touch_points, prev_active_touch_points, {finger_count: ButtonType.lkas})

      self.update_vehicle_bus(ret_sp, cp_adas)
      if self.CP_SP.flags & TeslaFlagsSP.TURN_SIGNALS:
        self.update_turn_signal(ret_sp, cp_adas)
    cp_party = can_parsers[Bus.party]

    cp_ap_party = can_parsers[Bus.ap_party]
    self.update_traffic_control(ret.vEgo, ret_sp, cp_ap_party)
    self.update_dashkit(ret, ret_sp, cp_ap_party)

    # wheelspin: rears faster than the fronts (in a turn the fronts run faster)
    w = passive_vl(cp_party, "ESP_wheelSpeeds")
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

    return button_events

  def update_traffic_control(self, v_ego: float, ret_sp: structs.CarStateSP, cp) -> None:
    # DAS_road (AP side, sent only near intersections): light, stop line (255 = none) and control type, from map, vision or
    # both (a sign hidden by a truck still counts). Values keep their frame time, are held 1 s across dropouts, and the
    # distance is dead-reckoned from that frame.
    road, now = cp.vl["DAS_road"], cp._last_update_nanos
    ts = cp.ts_nanos["DAS_road"]["DAS_trafficLightColor"]
    if road["DAS_stopLineDist"] < 255 and now - ts < FRESH_NS:
      # a stop sign with no stop line seen yet runs on map distance, which runs long (30 m seen): plan 40% of it beyond 10 m
      # (<= 30 m) closer. A distance > 3 m further than the held one within 0.5 s is noise (it alternates near the line).
      d, kind = float(road["DAS_stopLineDist"]), int(road["DAS_trafficControlType"])
      if kind in STOP_SIGN_TYPES and not road["DAS_stopLineVision"]:
        d -= min(0.4 * max(d - 10.0, 0.0), 30.0)
      farther = self.line is not None and d >= self.line_dist(ts, v_ego) + 3.0
      if not farther or ts - self.line[1] > FRESH_NS:
        if farther:
          self.tl = None  # that was the last line's
        self.line = (d, ts, kind)
        # only from a frame whose line was taken: a farther light's color is not this line's
        light = int(road["DAS_trafficLightColor"])
        if light in LIGHT_COLORS:
          self.tl = (light, ts)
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

  def update_dashkit(self, ret: structs.CarState, ret_sp: structs.CarStateSP, cp) -> None:
    DashKitFrames.start()  # from update(): only card runs it
    now = cp._last_update_nanos
    lanes = DashKitFrames.get(DAS_LANES, now, FRESH_NS)
    ret_sp.dasLanesValid = lanes is not None
    if lanes is not None:
      ret_sp.dasLeftLane, ret_sp.dasRightLane = bool(lanes & 1), bool(lanes & 2)
      ret_sp.dasLaneWidth, ret_sp.dasLanesRaw = 2.0 + 0.3125 * (lanes >> 4 & 15), lanes
    ret_sp.dasCarLogRaw, ret_sp.dasApDebugRaw, ret_sp.uiMapSpeedRaw, ret_sp.parkAssistRaw = (
      DashKitFrames.get(k, now, RAW_FRESH_NS) or 0 for k in (DAS_CAR_LOG, DAS_AP_DEBUG, UI_MAP_SPEED, PARK_ASSIST))

    # Auto lane change gate, per side: Tesla offers it, DAS_lanes shows a lane, and the blind spot and DAS_carLog's car in that
    # lane (it drops a car alongside up to 2.7 s before the blind spot warns) have stayed clear. Once the DashKit has been
    # seen, no DAS_carLog closes it; a car without one keeps stock lane changes.
    lead = DashKitFrames.get('lead', now, CAR_LOG_FRESH_NS)
    alc = int(cp.vl["DAS_status"]["DAS_autoLaneChangeState"])
    lanes, bsm = (ret_sp.dasLeftLane, ret_sp.dasRightLane), (ret.leftBlindspot, ret.rightBlindspot)
    for i in range(2):
      if bsm[i]:
        self.bsm_t[i] = now
      if lead is not None and 0.0 < (lead >> (28 + 12 * i) & 0xFFF) * 0.0625 < LC_NEAR_M:
        self.near_t[i] = now
    self.dashkit_seen = self.dashkit_seen or lead is not None
    ret_sp.lcGated = self.dashkit_seen
    clear = [lead is not None and now - self.bsm_t[i] >= LC_BSM_CLEAR_NS and now - self.near_t[i] >= LC_NEAR_CLEAR_NS for i in range(2)]
    ret_sp.lcLeftClear, ret_sp.lcRightClear = clear
    ret_sp.lcLeftOk, ret_sp.lcRightOk = (clear[i] and lanes[i] and alc in LC_OFFERED[i] for i in range(2))

  def line_dist(self, t: int, v_ego: float) -> float:
    # held stop line distance, dead-reckoned to time t (ns)
    return self.line[0] - v_ego * (t - self.line[1]) * 1e-9

  def update_turn_signal(self, ret_sp: structs.CarStateSP, cp) -> None:
    self.body_controls = dict(cp.vl["DAS_bodyControls"])
    self.body_controls_ts = cp.ts_nanos["DAS_bodyControls"]["DAS_turnIndicatorRequest"]
    self.body_controls_fresh = self.body_controls_ts > 0 and cp._last_update_nanos - self.body_controls_ts < PASSIVE_FRESH_NS
    stalk_ts = cp.ts_nanos["SCCM_leftStalk"]["SCCM_turnIndicatorStalkStatus"]
    fresh = stalk_ts > 0 and cp._last_update_nanos - stalk_ts < FRESH_NS
    self.turn_stalk = int(cp.vl["SCCM_leftStalk"]["SCCM_turnIndicatorStalkStatus"]) if fresh else None
    ret_sp.turnSignalSide, ret_sp.turnSignalStatus = int(self.turn_signal_side), int(self.turn_signal_status)

  @staticmethod
  def update_vehicle_bus(ret_sp: structs.CarStateSP, cp) -> None:
    ret_sp.regenPowerKw = float(passive_vl(cp, "ID252BMS_powerAvailable")["BMS_maxRegenPower"])
    ret_sp.wiperSpeed = int(passive_vl(cp, "DAS_bodyControls")["DAS_wiperSpeed"])
    # wet road: vision wet-road tag (1 = active) or the drive unit's slippery-surface flag
    ret_sp.wetRoad = (passive_vl(cp, "APP_VC_infoMessage")["APP_sceneTagWetRoad"] == 1 or
                      passive_vl(cp, "DI_chassisControlStatus")["DI_slipperySurfaceOnUI"] == 1)
    # pedestrian within 12 m ahead and 3 m either side (12.4 = none)
    ped = passive_vl(cp, "APP_pedestrianDetection")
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
