"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from collections import deque
from enum import IntEnum

from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CANBUS

GearShifter = structs.CarState.GearShifter


class Request(IntEnum):  # DAS_turnIndicatorRequest
  NONE = 0
  LEFT = 1
  RIGHT = 2
  CANCEL = 3


class Status(IntEnum):  # logged in carStateSP, append only
  OFF = 0
  WAITING = 1  # for the lamp
  ON = 2
  NOT_READY = 3  # test: not parked, or engaged. Highway: too slow, or not steering
  BUSY = 4  # another signal or the hazards were on
  LOCKED = 5  # the safety code refuses left and right for a while
  STALK = 6  # the driver took over
  CAR = 7  # the car sent a request of its own, as its cancel after a lane change
  TIMEOUT = 8
  NO_LAMP = 9
  STILL_ON = 10  # the lamp ignored the cancel
  FAULT = 11  # no more signals until a restart if it came after a frame of ours
  NO_DATA = 12  # the car's frames or the stalk's are missing


TRIES = 3  # frames without the lamp following
MAX_TIME = 10.  # s for the test. The safety code takes a left or right for this long after the first
HIGHWAY_MAX_TIME = 60.  # s, the caller ends it long before
HIGHWAY_MIN_SPEED = 41. * CV.KPH_TO_MS  # the safety code's 40 and a margin
LOCK_TIME = 16.  # s, the safety code's 15 s and the wait for a frame
FAULT_TIME = 3.  # s, a fault this soon after a frame of ours counts as caused by it


def create_turn_signal(packer, body_controls, request: Request):
  # a copy of the car's frame, which also holds its lights, wipers and heater
  values = {
    **body_controls,
    "DAS_turnIndicatorRequest": request,
    "DAS_bodyControlsCounter": (body_controls["DAS_bodyControlsCounter"] + 1) % 16,
  }
  if request != Request.CANCEL:
    values["DAS_turnIndicatorRequestReason"] = 1  # DAS_ACTIVE_NAV_LANE_CHANGE. The car's own cancels keep whatever was there
  # the vehicle bus DBC has no checksum support
  addr, dat, bus = packer.make_can_msg("DAS_bodyControls", CANBUS.vehicle, values)
  return addr, dat[:7] + bytes([((addr & 0xFF) + (addr >> 8) + sum(dat[:7])) & 0xFF]), bus


class TurnSignal:
  """Turn signals on command: answers the car's DAS_bodyControls frames until the lamp follows. The stalk always wins,
  and only a signal that was started here gets cancelled."""

  def __init__(self, test: bool = True):
    self.test = test
    self.commands: deque[int] = deque(maxlen=1)  # of the test, filled from another thread
    self.wanted = Request.NONE  # by the highway lane change
    self.highway = False  # who asked for the last signal
    self.side = Request.NONE  # ours, until its cancel is through
    self.status = Status.OFF
    self.canceling = False
    self.sent = False  # a left or right since the start
    self.locked = False
    self.faulted = False
    self.tries = 0
    self.frame = 0
    self.phase_frame = 0  # start of the signal or of its cancel
    self.sent_frame = -math.inf
    self.last_body_ts = 0

  def sent_within(self, seconds: float) -> bool:
    return (self.frame - self.sent_frame) * DT_CTRL < seconds

  def get_command(self, wanted: int) -> Request:
    test_command = Request(self.commands.popleft()) if self.commands and self.test else Request.NONE
    changed = wanted != self.wanted
    self.wanted = Request(wanted)
    if self.side == Request.NONE:
      # only when it starts to be wanted: one that the driver ended doesn't come back
      self.highway = changed and self.wanted != Request.NONE
      return self.wanted if self.highway else test_command
    if self.highway:
      return Request.NONE if self.wanted == self.side else Request.CANCEL
    return test_command

  def get_problem(self, CS, engaged: bool, steering: bool) -> Status | None:
    if self.faulted or CS.out.accFaulted or CS.out.invalidLkasSetting:
      return Status.FAULT
    if self.highway:
      ready = CS.out.gearShifter == GearShifter.drive and CS.out.vEgoRaw > HIGHWAY_MIN_SPEED and steering
    else:
      ready = CS.out.gearShifter == GearShifter.park and CS.out.standstill and not engaged
    if not ready or CS.summon:
      return Status.NOT_READY
    return Status.NO_DATA if CS.turn_stalk is None or not CS.body_controls_fresh else None

  def update(self, CS, engaged: bool, steering: bool = False, wanted: int = 0) -> Request:
    """The request to send now, or NONE. wanted: the side the highway lane change asks for."""
    self.frame += 1
    command = self.get_command(wanted)
    new_body = CS.body_controls_ts != self.last_body_ts
    self.last_body_ts = CS.body_controls_ts
    self.faulted |= CS.out.accFaulted and self.sent_within(FAULT_TIME)
    lamps = (CS.out.leftBlinker, CS.out.rightBlinker)
    problem = self.get_problem(CS, engaged, steering)

    if self.side == Request.NONE:
      if command in (Request.LEFT, Request.RIGHT):
        self.start(command, problem, CS.turn_stalk or any(lamps))
    elif CS.turn_stalk:
      self.release(Status.STALK)
    elif new_body and not self.canceling and CS.body_controls["DAS_turnIndicatorRequest"] == Request.CANCEL:
      self.cancel(Status.CAR)  # it does after a lane change. Ours along with it frees the safety code's lock
    elif new_body and CS.body_controls["DAS_turnIndicatorRequest"] in (Request.LEFT, Request.RIGHT):
      self.release(Status.CAR)
    elif lamps == (self.side == Request.RIGHT, self.side == Request.LEFT):  # the other side
      self.release(Status.BUSY)
    elif self.canceling:
      if self.elapsed() >= MAX_TIME:
        self.release(Status.STILL_ON)
    elif command == Request.CANCEL:
      self.cancel(Status.OFF)
    elif problem is not None:
      self.cancel(problem)
    elif self.elapsed() >= (HIGHWAY_MAX_TIME if self.highway else MAX_TIME):
      self.cancel(Status.TIMEOUT)

    # nothing gets through during the car's own parking, and hazards hide our lamp
    if self.side == Request.NONE or CS.summon or all(lamps):
      return Request.NONE

    lit = any(lamps)
    if not self.canceling:
      self.status = Status.ON if lit else Status.WAITING
      if lit:
        self.tries = 0
        return Request.NONE
      if new_body and (self.tries == TRIES or self.elapsed() >= MAX_TIME):
        self.cancel(Status.NO_LAMP)
    elif new_body and self.tries > 0 and (not lit or self.tries == TRIES):
      self.release(Status.STILL_ON if lit else self.status)
      self.locked = False
      return Request.NONE

    if not new_body:
      return Request.NONE
    self.tries += 1
    self.sent = True
    self.sent_frame = self.frame
    return Request.CANCEL if self.canceling else self.side

  def elapsed(self) -> float:
    return (self.frame - self.phase_frame) * DT_CTRL

  def start(self, side: int, problem: Status | None, busy: bool) -> None:
    if problem is not None:
      self.status = problem
    elif busy:
      self.status = Status.BUSY
    elif self.locked and self.sent_within(LOCK_TIME):
      self.status = Status.LOCKED
    else:
      self.side = Request(side)
      self.canceling = self.sent = False
      self.locked = True  # until a cancel is through
      self.tries = 0
      self.phase_frame = self.frame

  def cancel(self, status: Status) -> None:
    if not self.sent:
      self.release(status)
      return
    self.status = status
    self.canceling = True
    self.tries = 0
    self.phase_frame = self.frame

  def release(self, status: Status) -> None:
    self.side = Request.NONE
    self.status = status
