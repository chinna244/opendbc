"""The driver's turn signal tap, kept flashing until openpilot's lane change ends (MazdaFlagsSP.TURN_SIGNAL_EXTEND, off by default).

A tap of the stalk flashes 3 times (1.7 s), and most lane changes outlast it (160 of 165 with the driver's settings). The
stalk is in 0x91 (10 Hz and on change), the lamps in 0x9A about 0.02 s behind it. A second tap while they flash starts the
count of three again, with the flash it lands on as the first (13 of 13 logged). So each time the third flash lights, a short tap
to the driver's own side goes out, numbered on from the stalk's last frame. The stalk's sender is on the car's side of the panda and
keeps saying "off" in between. Whether the body takes the tap is not known from logs: the flash after it is the
proof, and without one nothing more is sent this drive.

It never starts a signal. An opposite tap, the hazards, a latched stalk or steering off ends it until the driver's next tap. The lamps
then finish their count. openpilot itself goes on seeing only the driver's own signal (driver_blinkers): the added flashes would
arm the turn slowdown and could start a second lane change. The panda checks every frame (mazda_turn_signal_tx).
"""
from opendbc.car import DT_CTRL
from opendbc.car.can_definitions import CanData

STALK_ADDR = 0x91
STALK_BUS = 0
SENT_SRC = 128  # a frame of ours the panda let out, returned

LEFT, RIGHT = 0, 1
SIDE_BITS = (0x20, 0x10)  # byte 1
HAZARD_BIT = 0x04

FLASHES = 3
OWN_FRAMES = int(2.1 / DT_CTRL)  # a tap's flashes, as carState holds them: 1.7 s from the press and the lamp hold
HELD_FRAMES = int(0.41 / DT_CTRL)  # the lamp hold alone, after a stalk held longer
TAP_FRAMES_MAX = int(0.7 / DT_CTRL)  # held longer is a latched stalk, whose release means off. Panda has the same
LIMIT_FRAMES = int(8.0 / DT_CTRL)  # from the driver's press: the tap's own flashes and about 6 s more. Panda has 8.05 s

# One tap: two of the stalk's periods, a frame every 20 ms in the first 60 ms after each real one. The next real frame is due
# at 100 ms, and two senders of one ID must not start together.
BURST_FRAMES = int(0.2 / DT_CTRL)
BURST_STEP = 2
BURST_AGE_MAX = 6
QUIET_FRAMES = int(1.1 / DT_CTRL)  # after the last frame of a tap. Panda asks for 1.0 s
# the flash after a tap comes 0.68 s after the one it was sent on
ANSWER_MIN_FRAMES = int(0.1 / DT_CTRL)
ANSWER_MAX_FRAMES = int(0.95 / DT_CTRL)
TAP_FRAMES_MIN = 4  # let out by the panda before a missing flash is the car's answer
DARK_FRAMES = int(2.0 / DT_CTRL)  # lamps off this long: no flash of ours is left


def stalk(dat: bytes) -> tuple[bool, bool, bool]:
  return bool(dat[1] & SIDE_BITS[LEFT]), bool(dat[1] & SIDE_BITS[RIGHT]), bool(dat[1] & HAZARD_BIT)


def create_tap(real: bytes, side: int, ahead: int) -> CanData:
  """The stalk's last frame with one side pressed, `ahead` numbers on. CHK: all eight bytes sum to 0x45 (4524 of 4524 real frames)."""
  dat = bytearray(real)
  dat[1] |= SIDE_BITS[side]
  dat[3] = (dat[3] & 0xF0) | ((dat[3] + ahead) & 0xF)
  dat[4] = 0
  dat[4] = (0x45 - sum(dat)) & 0xFF
  return CanData(STALK_ADDR, bytes(dat), STALK_BUS)


class TurnSignalExtend:
  def __init__(self):
    self.frame = 0
    self.raw: bytes | None = None  # the stalk's last frame
    self.raw_frame = 0
    self.pressed = (False, False, False)
    self.lat_active = False

    self.side: int | None = None  # the driver's tap that may be extended
    self.press_frame = 0
    self.own_until = [0, 0]  # frame until which the driver's own signal flashes, per side

    self.lamps = (False, False)
    self.flashes = 0  # of the running count of three, on self.side
    self.dark_frames = DARK_FRAMES
    self.masking = False  # a tap of ours went out and its flashes may still run

    self.burst_start: int | None = None
    self.ahead = 0  # frames sent since the stalk's last one
    self.last_sent = -QUIET_FRAMES
    self.answer_from: int | None = None  # the tap whose flash is still to come
    self.let_out = 0  # frames of that tap the panda let out
    self.ignored = False  # the car did not answer a tap: nothing more this drive

  def receive(self, frames: list[bytes], let_out: int = 0) -> None:
    """One CAN update, ahead of driver_blinkers: the stalk's frames, and how many of ours the panda let out."""
    self.frame += 1
    self.let_out += let_out
    for dat in frames:
      now = stalk(dat)
      for k in (LEFT, RIGHT):
        # the first frame heard is no press: when it began is not known
        if now[k] and not self.pressed[k] and self.raw is not None:
          self.side = k if self.lat_active else None
          self.press_frame = self.frame
          self.flashes = int(self.lamps[k])
          self.own_until[k] = self.frame + OWN_FRAMES
      if now[2] or (now[LEFT] and now[RIGHT]):
        self.side = None
      self.pressed = now
      self.raw, self.raw_frame, self.ahead = bytes(dat), self.frame, 0
    for k in (LEFT, RIGHT):
      if self.pressed[k]:
        self.own_until[k] = max(self.own_until[k], self.frame + HELD_FRAMES)
        if self.frame - self.press_frame > TAP_FRAMES_MAX:
          self.side = None

  def driver_blinkers(self, lamps: tuple[bool, bool], left: bool, right: bool) -> tuple[bool, bool]:
    """carState's blinkers, without the flashes openpilot's taps added."""
    if self.side is not None and lamps[self.side] and not self.lamps[self.side]:
      self.flashes += 1
      if self.answer_from is not None and self.frame - self.answer_from > ANSWER_MIN_FRAMES:
        self.answer_from = None
    self.lamps = lamps
    self.dark_frames = 0 if any(lamps) else self.dark_frames + 1
    if self.dark_frames >= DARK_FRAMES:
      self.masking = False
    if not self.masking or self.pressed[2]:
      return left, right
    return left and self.frame < self.own_until[LEFT], right and self.frame < self.own_until[RIGHT]

  def stop(self) -> None:
    self.burst_start = self.answer_from = None

  def update(self, lat_active: bool, change_side: int | None) -> list[CanData]:
    """change_side: the side openpilot is changing lanes to right now."""
    self.lat_active = lat_active
    if not lat_active:
      self.side = None
    if self.ignored or self.side is None or change_side != self.side or any(self.pressed) or \
       self.frame - self.press_frame > LIMIT_FRAMES:
      self.stop()
      return []

    if self.answer_from is not None and self.frame - self.answer_from > ANSWER_MAX_FRAMES:
      # a tap the panda held back says nothing about the car: only this lane change goes without
      self.ignored = self.let_out >= TAP_FRAMES_MIN
      self.side = None
      self.stop()
      return []

    if self.burst_start is None and self.lamps[self.side] and self.flashes >= FLASHES and self.frame - self.last_sent >= QUIET_FRAMES:
      self.burst_start = self.answer_from = self.frame
      self.flashes, self.let_out = 1, 0
    if self.burst_start is None:
      return []
    if self.frame - self.burst_start >= BURST_FRAMES:
      self.burst_start = None
      return []

    age = self.frame - self.raw_frame
    if age > BURST_AGE_MAX or age % BURST_STEP != 0:
      return []
    self.ahead += 1
    self.last_sent = self.frame
    self.masking = True
    return [create_tap(self.raw, self.side, self.ahead)]
