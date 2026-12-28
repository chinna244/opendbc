#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from opendbc.can import CANParser
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.mazda.values import DBC
from opendbc.car.mazda.radar_fallback import ACK, RADAR_RESP_ADDR, STRAY_FRAMES
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP

# Six tracks arrive on 0x361-0x366 at RADAR_HZ. 0x361-0x364 carry moving objects. 0x365 and 0x366
# carry stationary ones: RELV_OBJ is always raw 0x3FF (no value) and the range closes at
# -vEgo*cos(angle). They stay out: they almost never hold a lead the moving slots miss, and below
# 4 m/s radard's low-speed rule would stop for a stationary object in an empty lane.
RADAR_HZ = 10
RADAR_TRACK_ADDRS = list(range(0x361, 0x367))
RADAR_USABLE_ADDRS = RADAR_TRACK_ADDRS[:4]  # the moving-object slots
RADAR_TRIGGER_MSG = RADAR_TRACK_ADDRS[-1]  # 0x366, last in the burst
SENTINEL_DIST = 4095 * 0.0625   # 255.9375 m, raw 4095
SENTINEL_ANG = 2046 * 0.015625  # 31.96875 deg, raw 2046
SENTINEL_RELV = -16 * 0.0625    # -1.0 m/s, raw -16
# A slot that moves further than its own RELV explains in one frame holds another object. The swap
# count is flat from 3/1.5 m to 10/5 m and climbs below that from the lead's own jitter.
SLOT_JUMP_X = 4.0  # m
SLOT_JUMP_Y = 2.0  # m
FRAME_DT = 1 / RADAR_HZ
# fork: behind the Smart CAN Filter a lost radar falls back to the camera instead of a CAN error: past this silence
# (bursts come every 0.1 s, radard's radarTracks alive window is 0.5 s) card keeps publishing empty, temporarily-
# unavailable RadarData at the radar's own 10 Hz.
RADAR_LOST_FRAMES = int(0.25 / DT_CTRL)
RADAR_LOST_STEP = int(0.1 / DT_CTRL)


# Track IDs preserve the existing DBC message names for 0x361-0x366.
def _create_radar_can_parser(car_fingerprint):
  messages = [(addr, RADAR_HZ) for addr in RADAR_TRACK_ADDRS]
  return CANParser(DBC[car_fingerprint][Bus.radar], messages, 0)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.trigger_msg = RADAR_TRIGGER_MSG
    self.rcp = None if CP.radarUnavailable else _create_radar_can_parser(CP.carFingerprint)
    # fork: the radar stays online behind the Smart CAN Filter, and a lost one falls back to the camera's leads
    self.camera_fallback = bool(CP_SP.flags & MazdaFlagsSP.CAN_FILTER)
    # fork: under the race the same from the radar's answer to the race's fallback (radar_fallback.py) on
    self.race_fallback = bool(CP_SP.flags & MazdaFlagsSP.RADAR_FALLBACK) and not self.camera_fallback
    self.silent_frames = 0
    self.fallback_frames = 0  # reads since the radar's answer

  def update(self, can_strings):
    if self.race_fallback and not self.camera_fallback:
      self.camera_fallback = any(addr == RADAR_RESP_ADDR and src == 0 and bytes(dat[:3]) == ACK
                                 for _, frames in can_strings for addr, dat, src in frames)
      self.silent_frames = self.fallback_frames = 0
    if self.rcp is None or not self.camera_fallback:
      return super().update(can_strings)

    self.fallback_frames += 1
    self.updated_messages.update(self.rcp.update(can_strings))
    if self.trigger_msg not in self.updated_messages:
      self.silent_frames += 1
      if self.silent_frames < RADAR_LOST_FRAMES or (self.silent_frames - RADAR_LOST_FRAMES) % RADAR_LOST_STEP:
        return None
      return self._lost()

    self.silent_frames = 0
    rr = self._update(self.rcp, self.updated_messages)
    self.updated_messages.clear()
    # a burst already on its way at the answer is not the radar's return (one in 11 of 143 recorded answers had one)
    if self.race_fallback and self.fallback_frames > STRAY_FRAMES and not rr.errors.radarUnavailableTemporary:
      self.camera_fallback = False  # the radar is back, and the race with it: a loss is a CAN error again
    return rr

  def _lost(self):
    """fork: no tracks this burst: radard falls back to the camera's leads and selfdrived warns. A burst left incomplete
    by the dropout is discarded, so none of its frames reach the next one."""
    self.pts.clear()
    self.updated_messages.clear()
    ret = structs.RadarData()
    ret.errors.radarUnavailableTemporary = True
    return ret

  def _update(self, rcp, updated_messages):
    if not rcp.can_valid and self.camera_fallback:
      return self._lost()

    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    for addr in RADAR_USABLE_ADDRS:
      # fork: behind the filter a slot counts only from a frame of this burst: the parser keeps every address's last
      # values, so a frame missing from a burst would republish a stale track.
      if self.camera_fallback and addr not in updated_messages:
        self.pts.pop(addr, None)
        continue

      msg = rcp.vl[addr]

      dist = msg['DIST_OBJ']
      ang = msg['ANG_OBJ']
      relv = msg['RELV_OBJ']

      # Each sentinel is individually valid, so require the complete empty-slot signature.
      slot_empty = dist == SENTINEL_DIST and ang == SENTINEL_ANG and relv == SENTINEL_RELV
      if slot_empty:
        if addr in self.pts:
          del self.pts[addr]
        continue

      azimuth = math.radians(ang)
      d_rel = math.cos(azimuth) * dist
      y_rel = -math.sin(azimuth) * dist

      # a new object in the slot gets a new track, so radard does not carry the old one's filter over
      pt = self.pts.get(addr)
      if pt is None or abs(d_rel - pt.dRel - relv * FRAME_DT) > SLOT_JUMP_X or abs(y_rel - pt.yRel) > SLOT_JUMP_Y:
        pt = self.pts[addr] = structs.RadarData.RadarPoint()
        pt.trackId = self.track_id
        self.track_id += 1

      pt.dRel = d_rel
      pt.yRel = y_rel
      pt.vRel = relv

    ret.points = list(self.pts.values())
    return ret
