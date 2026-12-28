"""fork: the Smart CAN Filter handing over to openpilot standing in for the radar when the board drops out (can_filter.py).

A board that stops filtering lets the radar's own cruise frames back to the car, with the radar in cruise too: it follows the
PCM's (route 74, all 3 engagements). openpilot has to stop sending beside them, and without this the car could go on in its own
cruise with openpilot saying it is lost. Here openpilot takes over as after a radar fault under the race (radar_fallback.py):

    IDLE      the filter, or, once the board was lost and nothing took over, no openpilot cruise for the drive
    ASKED     the board dropped out while openpilot drove: the radar is asked to go silent. openpilot's cruise frames go on only
              until one of the radar's is heard, so the two never run together. openpilot stays engaged through it, FILTER_ASK_FRAMES
              at most: a radar answers within 10 ms (28 moving takeovers, none of them behind the board)
    OFF       the radar acknowledged: the radar teardown's code runs (CC.can_filter is None)
    SEVERED   nothing of the radar's heard and no answer: a dead board cuts it off from the car (it has no bypass). openpilot
              goes on as it was, with the radar's other frames for the camera, until the radar is heard: then it is ASKED

A radar that is heard and does not answer keeps the car. openpilot's cruise is over then, and the car's own is cancelled
(cancel_wanted) so that it does not drive on under a lost cruise alert.
The panda sees a lost board on its own (safety/modes/mazda_fallback.h) and allows the request and the presses only then.
"""
from opendbc.car import DT_CTRL, uds
from opendbc.car.carlog import carlog
from opendbc.car.mazda.can_filter import FACTORY_CRUISE_ADDRS
from opendbc.car.mazda.carstate import QUIT_HOLD_BTN_FRAMES
from opendbc.car.mazda.radar_fallback import ACK, ANSWER_FRAMES, ASK_STEP, RADAR_RESP_ADDR, SPEED_FRAMES, STRAY_FRAMES, FallbackAlert, FallbackState, \
  RadarFallback
from opendbc.car.mazda.radar_session import RADAR_BUS, create_radar_session_msg

FILTER_ASK_FRAMES = int(0.3 / DT_CTRL)  # three requests
LATE_FRAMES = int(0.1 / DT_CTRL)        # a request this recent may still be answered: not lost yet
CANCEL_WATCH_FRAMES = int(0.5 / DT_CTRL)  # openpilot's own SET, sent just before, may still take
TAKEOVERS = 3                           # a drive: a board or radar that keeps coming and going is given up
RADAR_ADDRS = (*FACTORY_CRUISE_ADDRS, 0x499, *range(0x361, 0x367))


class FilterFallback(RadarFallback):
  def __init__(self) -> None:
    super().__init__()
    self.engaged = False          # openpilot drove on the last control frame
    self.takeovers = 0
    self.begin = False            # an episode the next control frame has to start
    self.ask_frames = 0
    self.cancel_watch = 0         # control frames after giving up in which the car's cruise is still to be cancelled
    self.cancel_wanted = False
    self.cruise_heard = False     # one of the radar's cruise frames since the board was lost, and any of its frames
    self.radar_heard = False
    self.btn_age = QUIT_HOLD_BTN_FRAMES
    self.speed_before: float | None = None  # the driver's speed, still being stepped back to when the radar was asked again
    self.board_failed = False
    self.radar_silent_frames = 0

  @property
  def held_speed(self) -> float | None:
    if self.state == FallbackState.ASKED and self.speed_before is not None:
      return self.speed_before
    return super().held_speed

  @property
  def cut_off(self) -> bool:
    """A lost board and nothing of the radar's heard: the car is without it, and without its emergency braking."""
    return self.board_failed and self.state != FallbackState.OFF and self.radar_silent_frames >= FILTER_ASK_FRAMES

  @property
  def off(self) -> bool:
    return self.state in (FallbackState.OFF, FallbackState.SEVERED)

  @property
  def stray(self) -> bool:
    return self.state == FallbackState.OFF and self.off_frames < STRAY_FRAMES

  @property
  def bridging(self) -> bool:
    """openpilot owns cruise without the board and without the radar's answer."""
    return self.state in (FallbackState.ASKED, FallbackState.SEVERED)

  @property
  def standing_in(self) -> bool:
    """... and its cruise frames are the only ones."""
    return self.bridging and not self.cruise_heard

  @property
  def radar_absent(self) -> bool:
    return self.bridging and not self.radar_heard

  @property
  def given_up(self) -> bool:
    return self.state == FallbackState.IDLE and self.asked_frames >= LATE_FRAMES

  def _ask(self) -> None:
    self.speed_before = self.held_speed
    self.state = FallbackState.ASKED
    self.takeovers += 1
    self.acked = False
    self.ask_frames = 0
    self.cruise_heard = self.radar_heard = False
    self.begin = True

  def give_up(self, reason: str) -> None:
    self.state = FallbackState.IDLE
    self.episode = self.begin = False
    self.speed_frames = SPEED_FRAMES
    self.alert = FallbackAlert.NONE
    self.cancel_watch = CANCEL_WATCH_FRAMES
    carlog.warning({"event": "mazdaRadarFallback", "state": "given up", "reason": reason})

  def _ask_radar(self) -> list:
    return []  # _ask_or_end: here the asking must end on its own, whatever becomes of the episode

  def _ask_or_end(self, CS) -> list:
    """Every control frame in ASKED. No other way out of it but the radar's answer (receive)."""
    self._touch(CS)
    frames, self.ask_frames = self.ask_frames, self.ask_frames + 1
    if self.ended:
      self.give_up("driver")
    elif frames >= FILTER_ASK_FRAMES and self.radar_heard:
      self.give_up("radar did not answer")
    elif frames >= FILTER_ASK_FRAMES:
      self.state = FallbackState.SEVERED
      self.off_frames = 0
      carlog.warning({"event": "mazdaRadarFallback", "state": "radar cut off", "frames_after_fault": self.fault_frames})
    elif frames % ASK_STEP == 0:
      self.asked_frames = 0
      return [create_radar_session_msg(uds.SESSION_TYPE.PROGRAMMING)]
    return []

  def receive(self, can_packets, lost: bool = False, board_failed: bool = False) -> None:
    """CarInterface.update, ahead of carstate. lost: this read ended the board's confirmed mode. board_failed: it is lost, or
    never confirmed, for the drive."""
    self.board_failed = board_failed
    self.off_frames += 1
    self.asked_frames += 1
    cruise = radar = bus = False
    for _t, frames in can_packets:
      for addr, dat, src in frames:
        if src != RADAR_BUS:
          continue
        bus = True
        if addr in RADAR_ADDRS:
          radar = True
          cruise |= addr in FACTORY_CRUISE_ADDRS
        elif addr == RADAR_RESP_ADDR and bytes(dat[:3]) == ACK and self.state != FallbackState.OFF and self.asked_frames < ANSWER_FRAMES:
          # also after it was given up: the radar and the panda have both gone over by then
          self.acked = True

    # a bus without any traffic says nothing about the radar
    self.radar_silent_frames = 0 if radar else self.radar_silent_frames + bus
    returned = cruise and self.off and not self.stray
    if lost or returned:
      if self.engaged and self.takeovers < TAKEOVERS:
        self._ask()
      else:
        self.give_up("board lost" if lost else "radar back")
    if self.bridging:
      self.cruise_heard |= cruise
      self.radar_heard |= radar
    if self.acked and self.state != FallbackState.OFF:
      self.acked = False
      self.state = FallbackState.OFF
      self.off_frames = 0
      carlog.warning({"event": "mazdaRadarFallback", "state": "radar off", "frames_after_fault": self.fault_frames})

  def update(self, CC, CS, packer, CP, frame: int, accel: float = 0., buttons_busy: bool = False) -> list:
    self.engaged = CC.enabled
    self.btn_age = 0 if CS.cancel_button or CS.wheel_main else self.btn_age + 1
    if self.begin:
      self.begin = False
      held = self.speed_before
      self._begin(CS, frame, self.btn_age < QUIT_HOLD_BTN_FRAMES, CS.crz_speed if held is None else held)
      self.alert = FallbackAlert.RESTARTING  # under way and not said yet
      if held is not None:
        self.speed_frames = 0  # goes on once the radar is off
    can_sends = self._ask_or_end(CS) if self.state == FallbackState.ASKED else []
    settled, said = not self.episode, self.alert
    can_sends += self._drive(CC, CS, packer, CP, frame, accel, buttons_busy)
    if settled and self.off and not CC.enabled and CS.cruise_enabled:
      self.alert = said  # the car's cruise alone, ending or not taken up yet: no "camera only"
    if self.off and CC.enabled:
      # an answer that came as it was given up, before openpilot let go
      self.cancel_wanted, self.cancel_watch = False, 0
    self.cancel_wanted |= self.cancel_watch > 0
    self.cancel_watch = max(self.cancel_watch - 1, 0)
    # until the car's cruise is over, whatever is pressed: a SET from here is the driver's own
    self.cancel_wanted &= bool(CS.pcm_active)
    return can_sends
