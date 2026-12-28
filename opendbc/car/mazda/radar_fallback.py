"""fork: the radar race handing over to the radar teardown when the live radar faults.

Under the race the radar stays on and owns cruise, so a fault of its own (the dash's FSC error) takes cruise away for as long
as it reports one: route 0000004f t+641.7, still refused 47 s later. Here openpilot silences the radar on the frame it reports
the fault and stands in for it, as the radar teardown does (radar_session.py, carcontroller.update_teardown), on the camera's
leads and without the radar's emergency braking. The PCM leaves cruise 50 to 100 ms after the radar does; a silenced radar
acknowledges within 10 ms (28 moving takeovers), so cruise may never drop. If it does, openpilot presses main and SET itself,
once per fault, for RESTART_FRAMES, and only while the driver has touched nothing. The panda enforces all of it on its own
(safety/modes/mazda_fallback.h) and is stricter where the two could differ.

The driver gets the radar back as after any takeover: main off, then on.

    IDLE      the race
    ASKED     programming session requested; the race still runs until the radar acknowledges
    OFF       acknowledged: the teardown's code runs, CC.radar_teardown and CS.radar_teardown are set
"""
from enum import StrEnum

from opendbc.car import DT_CTRL, structs
from opendbc.car.carlog import carlog
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.carstate import QUIT_HOLD_BTN_FRAMES
from opendbc.car.mazda.radar_session import RADAR_BUS, create_radar_session_msg
from opendbc.car.mazda.values import Buttons
from opendbc.car import uds
from opendbc.sunnypilot.car.mazda.mads import create_mrcc_off_cmd

GearShifter = structs.CarState.GearShifter

RADAR_CTRL_ADDR = 0x21C
RADAR_INFO_ADDR = 0x21B
RADAR_RESP_ADDR = 0x76C
FAULT_MASK = 0x10  # CRZ_CTRL byte 0: 4 FSC cancels and the 2 refusals after them, nowhere else in 341 segments
ACK = b"\x06\x50\x02"

ASK_STEP = int(0.1 / DT_CTRL)
ANSWER_FRAMES = int(1.0 / DT_CTRL)   # the panda's MAZDA_FB_ANSWER_US
ASK_FRAMES = int(0.9 / DT_CTRL)      # under the panda's MAZDA_FB_REQUEST_US
RESTART_FRAMES = int(1.9 / DT_CTRL)  # under the panda's MAZDA_FB_RESTART_US
PRESS_STEP = int(0.1 / DT_CTRL)      # CRZ_BTNS' native 10 Hz, as a held button looks (icbm.HOLD_PERIOD)
MAIN_STEP = int(0.2 / DT_CTRL)       # main is a toggle, and PEDALS has shown a press 10 to 87 ms after it (276 presses): never a second too soon
STRAY_FRAMES = int(0.1 / DT_CTRL)    # the panda's MAZDA_FB_STRAY_US: a radar frame already on its way at the acknowledgement
SPEED_STEP = int(0.4 / DT_CTRL)      # the body registers a press per 200 ms (icbm.py), and the held speed has to show it first
KEPT_FRAMES = int(0.5 / DT_CTRL)      # cruise still on this long after the radar went off: say so (the PCM drops within 0.1 s)
SPEED_FRAMES = int(15.0 / DT_CTRL)
QUIET_FRAMES = int(0.5 / DT_CTRL)     # a drop is said this long after it at the latest
LOUD_ACCEL = -0.3  # m/s2, and MAZDA's own minimum set speed: a car braking or this slow is not left without a word
LOUD_SPEED = 30. / 3.6
SPEED_TOL = 0.2  # m/s, under half a dash step


class FallbackState(StrEnum):
  IDLE = "idle"
  ASKED = "asked"
  OFF = "off"
  SEVERED = "severed"  # the Smart CAN Filter's alone (filter_fallback.py)


class FallbackAlert(StrEnum):
  """What the driver is told; cereal CarStateZP.RadarFallback by name."""
  NONE = "none"
  RESTARTING = "restarting"    # cruise dropped a moment ago, openpilot is bringing it back: not said yet
  CAMERA_ONLY = "cameraOnly"   # the radar is off and cruise is on
  PRESS_SET = "pressSet"       # the radar is off, cruise is the driver's to set
  PRESS_MAIN = "pressMain"     # the same with main off
  CRUISE_LOST = "cruiseLost"   # cruise dropped: at once where the car needed it, else once it has not come straight back


class RadarFallback:
  cancel_wanted = False  # the filter's (filter_fallback.py)

  def __init__(self) -> None:
    self.state = FallbackState.IDLE
    self.alert = FallbackAlert.NONE
    self.fault = False           # the radar's last CRZ_CTRL
    self.fault_prev = False
    self.acked = False
    self.asked_frames = ANSWER_FRAMES  # since the last session request
    self.radar_heard = False     # a CRZ_INFO of the radar's in the last CAN read
    self.off_frames = 0
    self.episode = False         # a fault that came while openpilot drove, not yet settled
    self.fault_frames = 0
    self.ended = False           # the driver braked, cancelled or turned main off since the fault
    self.touched = False         # ... or pressed the gas or any other button, or left drive
    self.set_by_driver = False   # ... or a button that changes the held speed
    self.came_back = False       # the PCM took openpilot's SET
    self.dropped_frames = 0
    self.accel = 0.              # openpilot's command as cruise dropped
    self.dropped = False         # the PCM has left cruise since the fault
    self.car_dropped_main = False  # main went off by the fault, not by the driver: no hand-back for it
    self.last_press = -PRESS_STEP
    self.set_speed = 0.
    self.speed_frames = SPEED_FRAMES

  @property
  def off(self) -> bool:
    return self.state == FallbackState.OFF

  @property
  def stray(self) -> bool:
    return self.off and self.off_frames < STRAY_FRAMES

  @property
  def restoring_speed(self) -> bool:
    return self.off and self.speed_frames < SPEED_FRAMES

  @property
  def held_speed(self) -> float | None:
    """The driver's set speed, for openpilot to drive to while the car's own differs: from its drop until it is stepped back.
    SET takes the speed the car is doing, which can be above the driver's (slowing down to it) as well as below."""
    return self.set_speed if self.off and self.set_speed > 0. and (self.restoring_speed or (self.episode and self.dropped)) else None

  def receive(self, can_packets) -> bool:
    """CarInterface.update, ahead of carstate. True on the read the car goes over to the teardown."""
    self.radar_heard = False
    for _t, frames in can_packets:
      for addr, dat, src in frames:
        if src != RADAR_BUS:
          continue
        if addr == RADAR_CTRL_ADDR and len(dat) == 8:
          self.fault = bool(dat[0] & FAULT_MASK)
        elif addr == RADAR_INFO_ADDR:
          self.radar_heard = True
        elif addr == RADAR_RESP_ADDR and bytes(dat[:3]) == ACK and not self.off and self.asked_frames < ANSWER_FRAMES:
          # also after the driver stepped in: the panda and the radar have both gone over by then
          self.acked = True
    self.off_frames += 1
    self.asked_frames += 1
    if self.acked and not self.off:
      self.state = FallbackState.OFF
      self.off_frames = 0
      carlog.warning({"event": "mazdaRadarFallback", "state": "radar off", "frames_after_fault": self.fault_frames})
      return True
    return False

  def _touch(self, CS) -> None:
    out = CS.out
    self.set_by_driver |= bool(CS.accel_button or CS.decel_button or CS.resume_button)
    self.ended |= bool(out.brakePressed or CS.cancel_button or CS.wheel_main)
    self.touched |= bool(self.ended or out.gasPressed or self.set_by_driver or CS.distance_button or
                         CS.distance_more_button or CS.wheel_tja or out.gearShifter != GearShifter.drive or out.doorOpen or out.seatbeltUnlatched)

  def update(self, CC, CS, packer, CP, frame: int, accel: float = 0., buttons_busy: bool = False) -> list:
    """Every control frame, before the race's or the teardown's own frames. accel: the last command. buttons_busy: openpilot is
    already pressing for something else (the arm a TJA press causes), which was the driver's."""
    can_sends = []
    rising = self.fault and not self.fault_prev
    self.fault_prev = self.fault
    if self.state == FallbackState.IDLE and rising and CC.enabled:
      self.state = FallbackState.ASKED
      self.acked = False
      # a press this recent may be what ended cruise, as for the radar-quit hold and in the panda
      self._begin(CS, frame, CS.quit_hold_btn_age < QUIT_HOLD_BTN_FRAMES, CS.crz_speed)
    can_sends.extend(self._drive(CC, CS, packer, CP, frame, accel, buttons_busy))
    return can_sends

  def _begin(self, CS, frame: int, just_pressed: bool, set_speed: float) -> None:
    self.episode, self.fault_frames = True, 0
    self.ended = self.touched = just_pressed
    self.set_by_driver = self.dropped = self.came_back = self.car_dropped_main = False
    self.last_press = frame - MAIN_STEP
    self.set_speed = set_speed
    self.speed_frames = SPEED_FRAMES
    self.alert = FallbackAlert.NONE
    carlog.warning({"event": "mazdaRadarFallback", "state": "radar fault", "v_ego": CS.out.vEgo})

  def _drive(self, CC, CS, packer, CP, frame: int, accel: float, buttons_busy: bool) -> list:
    can_sends = []
    if self.episode:
      self._touch(CS)
      # openpilot disengaged with the car still in cruise: its own doing, not the fault's, and not undone here
      self.touched |= buttons_busy or (not CC.enabled and CS.pcm_active and not self.dropped)
      if not self.dropped:
        self.accel = accel
      can_sends.extend(self._update_episode(CC, CS, packer, CP, frame))
      self.fault_frames += 1
    elif self.off:
      # settled: the driver's own SET or main moves the line on, and main back on arms the hand-back again
      if CS.cruise_enabled:
        self.alert = FallbackAlert.CAMERA_ONLY
      elif self.alert in (FallbackAlert.NONE, FallbackAlert.PRESS_MAIN) and (self.alert == FallbackAlert.NONE or CS.mrcc_armed_raw):
        self.alert = self._press_alert(CS)
    if CS.mrcc_armed_raw and (self.dropped or not self.episode):
      self.car_dropped_main = False

    if self.restoring_speed:
      can_sends.extend(self._restore_speed(CC, CS, packer, CP, frame))
    return can_sends

  def _update_episode(self, CC, CS, packer, CP, frame: int) -> list:
    can_sends = []
    pcm_active = CS.pcm_active
    if self.state == FallbackState.ASKED:
      can_sends.extend(self._ask_radar())

    if not pcm_active and not self.dropped:
      self.dropped = True
      carlog.warning({"event": "mazdaRadarFallback", "state": "cruise dropped", "frames_after_fault": self.fault_frames})
    if self.dropped and not CS.mrcc_armed_raw and not self.ended:
      self.car_dropped_main = True

    self.dropped_frames = self.dropped_frames + 1 if self.dropped else 0
    self.came_back |= self.dropped and pcm_active
    if self.came_back and pcm_active and CC.enabled:
      self._settle(FallbackAlert.CAMERA_ONLY if self.off else FallbackAlert.NONE)
      self.speed_frames = 0 if self.off and not self.set_by_driver else SPEED_FRAMES
    elif self.came_back and not pcm_active:
      # openpilot did not take the cruise it asked for (a no-entry of its own): not a second time
      self._settle(self._press_alert(CS) if self.touched else FallbackAlert.CRUISE_LOST)
    elif self.touched and self.dropped:
      # the driver has the car: cruise is theirs to set
      self._settle(self._press_alert(CS) if self.off else FallbackAlert.NONE)
    elif self.fault_frames >= RESTART_FRAMES:
      self._settle(FallbackAlert.CRUISE_LOST if self.dropped else FallbackAlert.CAMERA_ONLY if self.off else FallbackAlert.NONE)
    elif self.off and not self.dropped and self.off_frames >= KEPT_FRAMES:
      self.alert = FallbackAlert.CAMERA_ONLY
    elif self.dropped:
      loud = self.dropped_frames >= QUIET_FRAMES or self.accel < LOUD_ACCEL or CS.out.vEgo < LOUD_SPEED
      self.alert = FallbackAlert.CRUISE_LOST if loud else FallbackAlert.RESTARTING
      if self.state == FallbackState.OFF and not pcm_active and frame - self.last_press >= (PRESS_STEP if CS.mrcc_armed_raw else MAIN_STEP):
        # main is a toggle: pressed only while PEDALS reads it off
        can_sends.append(mazdacan.create_button_cmd(packer, CP, CS.crz_btns_counter, Buttons.SET_PLUS) if CS.mrcc_armed_raw else
                         create_mrcc_off_cmd(packer, CS.crz_btns_counter))
        self.last_press = frame
    return can_sends

  def _ask_radar(self) -> list:
    if self.ended or self.fault_frames >= ASK_FRAMES:
      self.state = FallbackState.IDLE  # the driver has it, or the radar did not answer: the race goes on
      carlog.warning({"event": "mazdaRadarFallback", "state": "not taken", "driver": self.ended})
    elif self.fault_frames % ASK_STEP == 0:
      self.asked_frames = 0
      return [create_radar_session_msg(uds.SESSION_TYPE.PROGRAMMING)]
    return []

  def _press_alert(self, CS) -> FallbackAlert:
    return FallbackAlert.PRESS_SET if CS.mrcc_armed_raw else FallbackAlert.PRESS_MAIN

  def _settle(self, alert: FallbackAlert) -> None:
    self.episode = False
    self.alert = alert
    carlog.warning({"event": "mazdaRadarFallback", "state": "settled", "alert": str(alert), "frames_after_fault": self.fault_frames})

  def _restore_speed(self, CC, CS, packer, CP, frame: int) -> list:
    """Step the car's held speed back to the driver's own. openpilot drives to that one meanwhile (held_speed). A press of the
    gas changes neither, so it goes on through one; the driver's buttons, the brake or cruise going end it."""
    self.speed_frames += 1
    self._touch(CS)
    if self.ended or self.set_by_driver or not CS.pcm_active:
      self.speed_frames = SPEED_FRAMES
    elif self.speed_frames <= SPEED_STEP:
      pass  # the held speed still reads the old one right after SET
    elif abs(CS.crz_speed - self.set_speed) <= SPEED_TOL:
      self.speed_frames = SPEED_FRAMES
    elif CC.enabled and frame - self.last_press >= SPEED_STEP:
      self.last_press = frame
      button = Buttons.SET_PLUS if CS.crz_speed < self.set_speed else Buttons.SET_MINUS
      return [mazdacan.create_button_cmd(packer, CP, CS.crz_btns_counter, button)]
    return []

  def radar_back(self) -> None:
    """The radar is the car's again: the race from here."""
    carlog.warning({"event": "mazdaRadarFallback", "state": "radar back"})
    self.__init__()
