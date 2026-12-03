"""Auto Hold, turned on once per ignition by openpilot (MazdaFlagsSP.AUTO_HOLD, off by default).

With Auto Hold holding the car, the CX-5 applies its parking brake by itself at ignition off, but Auto
Hold is off again at every start. The button lives in 0x203 (50 Hz, byte 3 bit 0); the body answers in
0x79 byte 3 bits 6-7 (0 off, 1 on, 3 refused) about 0.11 s later. On the parked car on 2026-12-03,
copies of the button module's own frames with that bit set, each sent right after a real one and
numbered as the next, turned Auto Hold on after 6 frames, and ignition off then set the parking brake
with no switch press.

The car takes the press belted with the doors closed. The button toggles, so a press goes out only with
the status off. A press the car refuses or ignores is tried again after RETRY_FRAMES; once Auto Hold has
been on, whoever turned it on, nothing more is sent until the controller starts again (the next ignition,
or an openpilot restart within one). The panda checks every frame
against the real one it just heard, and the status.
"""
from opendbc.car import DT_CTRL
from opendbc.car.can_definitions import CanData

BUTTON_ADDR = 0x203
STATUS_ADDR = 0x79
BUTTON_BUS = 0

STATUS_OFF = 0
STATUS_ON = 1

# The controller sends before the panda has left its startup mode (0.2 s on 2a, 30 and 31), which refuses
# every frame.
STARTUP_FRAMES = int(3.0 / DT_CTRL)
# A refusal shows for 1.75 s (route 38), and a press sent before the answer could turn Auto Hold back off.
# Panda asks for a shorter quiet time between presses (MAZDA_AUTO_HOLD_QUIET_US).
RETRY_FRAMES = int(3.0 / DT_CTRL)
# The car drops a remembered Auto Hold to status 0 while unbelted and restores it by itself 0.04 s after the
# belt (route ff, t=1301.3): a press on top of that would turn it off.
SETTLE_FRAMES = int(0.5 / DT_CTRL)
# Panda caps a press at the same number (MAZDA_AUTO_HOLD_MAX_FRAMES).
PRESS_FRAMES_MAX = 12
PRESS_LIMIT_FRAMES = int(0.5 / DT_CTRL)


def button_pressed(dat: bytes) -> bool:
  return bool(dat[3] & 1)


def switch_used(dat: bytes) -> bool:
  return bool(dat[6] & 0xC0)  # the parking brake switch, release or apply


def status(dat: bytes) -> int:
  return dat[3] >> 6


def create_press(real: bytes) -> CanData:
  """The frame the button module would send next with Auto Hold pressed: CHK + CTR is fixed by the
  rest of the payload and drops by one with the button bit (checked on 614 real pressed frames)."""
  dat = bytearray(real)
  ctr = (real[4] >> 4) + 1
  chk = real[5] + (real[4] >> 4) - 1
  dat[3] |= 1
  dat[4] = ((ctr & 0xF) << 4) | (real[4] & 0xF)
  dat[5] = (chk - (ctr & 0xF)) & 0xFF
  return CanData(BUTTON_ADDR, bytes(dat), BUTTON_BUS)


class AutoHoldPress:
  def __init__(self):
    self.done = False
    self.wait = STARTUP_FRAMES  # frames until a press may start
    self.pressing = 0  # frames since this press started
    self.sent = 0  # frames sent in this press

  def stop(self) -> None:
    self.wait, self.pressing, self.sent = RETRY_FRAMES, 0, 0

  def update(self, CS) -> list[CanData]:
    raw, epb = CS.auto_hold_button_raw, CS.epb_raw
    if self.done or raw is None or epb is None:
      self.wait = max(self.wait - 1, 0)
      return []
    if status(epb) == STATUS_ON:
      self.done = True
      return []

    # the driver is on one of the switches: leave it to them, and to the car's answer
    if button_pressed(raw) or switch_used(raw):
      self.stop()
      return []
    if CS.out.seatbeltUnlatched or CS.out.doorOpen:
      if self.pressing > 0:
        self.stop()
      self.wait = max(self.wait - 1, SETTLE_FRAMES)
      return []
    if self.wait > 0:
      self.wait -= 1
      return []

    if status(epb) != STATUS_OFF:
      if self.pressing > 0:
        self.stop()
      return []

    self.pressing += 1
    if self.sent >= PRESS_FRAMES_MAX or self.pressing > PRESS_LIMIT_FRAMES:
      self.stop()
      return []
    if CS.auto_hold_button_age != 0:
      return []  # one copy per real frame
    self.sent += 1
    return [create_press(raw)]
