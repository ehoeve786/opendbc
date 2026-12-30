"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import DT_CTRL, structs

HANDS_ON_PAUSE_LEVEL = 3  # the EPS drops angle control at this hands on level, matches panda safety
RESUME_HANDS_OFF_TIME = 0.5  # s without the driver steering before angle control is requested again


class HandsOnPause:
  """Pauses steering while the driver holds the wheel firmly and resumes once they let go."""
  def __init__(self):
    self.paused = False
    self.hands_off_frames = 0

  def is_firm_pull(self, CS: structs.CarState) -> bool:
    """Reason to pause before the EPS drops angle control."""
    return False

  def is_hands_off(self, CS: structs.CarState) -> bool:
    return not CS.steeringPressed

  def get_resume_time(self, CS: structs.CarState) -> float:
    return RESUME_HANDS_OFF_TIME

  def update(self, lat_requested: bool, hands_on_level: int, CS: structs.CarState) -> bool:
    if not lat_requested:
      self.paused = False
    elif hands_on_level >= HANDS_ON_PAUSE_LEVEL or (not self.paused and self.is_firm_pull(CS)):
      self.paused = True
      self.hands_off_frames = 0
    elif self.paused:
      self.hands_off_frames = self.hands_off_frames + 1 if self.is_hands_off(CS) else 0
      self.paused = self.hands_off_frames * DT_CTRL < self.get_resume_time(CS)
    return self.paused
