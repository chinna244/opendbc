"""The radar race's fallback in a closed loop: the real CarInterface and the real panda safety code, against a radar that answers
UDS and a PCM that can leave cruise. The traffic around them is the caller's: made up (test_mazda_radar_fallback.py) or a
recorded drive's.

Timing as on the road (route 0000004f t+613): a CAN read every 10 ms, openpilot's answer 5 ms later, a silenced radar's
acknowledgement in the next read."""
from opendbc.car import structs
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.mazdacan import crz_info_accel
from opendbc.safety.tests.libsafety import libsafety_py

LongCtrlState = structs.CarControl.Actuators.LongControlState
RADAR_ADDRS = (0x21b, 0x21c, 0x499, *range(0x361, 0x367))
ACC, SET_ALLOWED, ENDED = 0x02, 0x04, 0x10
MPH = 1.609344


class Pcm:
  """Leaves cruise on: a cruise-ending CRZ_INFO it takes, the radar's fault for fault_ms, no CRZ_INFO for 110 ms, or at drop_ms
  after the fault whatever it is sent (then main too). A press is an edge of the buttons on the wire. deaf: never takes SET."""
  def __init__(self, armed=True, active=True, kph=100., drop_ms=None, main_drops=True, deaf=False, fault_ms=60, main_ms=40):
    self.armed, self.active, self.kph = armed, active, kph
    self.drop_ms, self.main_drops, self.deaf, self.fault_ms = drop_ms, main_drops, deaf, fault_ms
    self.main_ms = main_ms  # from a main press to PEDALS showing it
    self.counter = None
    self.last_info = self.fault_t = self.ends_t = None
    self.set_allowed = self.fault = self.available = False
    self.pressed: set[str] = set()
    self.todo: list = []
    self.main_toggles = 0
    self.accel = 0.
    self.repeats = 0
    self.why = None

  def frame(self, t, addr, dat, v_kph):
    if addr == 0x21b:
      ctr = dat[6] & 0xf
      if ctr == self.counter:
        self.repeats += 1
        return
      self.counter, self.last_info = ctr, t
      self.set_allowed = bool(dat[4] & SET_ALLOWED)
      if dat[4] & ACC:
        self.ends_t, self.accel = None, crz_info_accel(bytes(dat))
      elif self.ends_t is None and self.active:
        self.ends_t = t
    elif addr == 0x21c:
      self.fault = bool(dat[0] & 0x10)
      self.available = bool(dat[2] & 0x02)
      self.fault_t = (t if self.fault_t is None else self.fault_t) if self.fault else None
    elif addr == 0x9d:
      now = {n for n, on in (("main", dat[1] & 0x80), ("set", dat[0] & 0x10), ("minus", dat[0] & 0x20), ("res", dat[0] & 0x04), ("cancel", dat[0] & 0x03))
             if on}
      for n in now - self.pressed:
        self.todo.append((t + (60 if n in ("set", "minus") else self.main_ms), n, v_kph))
      self.pressed = now

  def tick(self, t, fault_at):
    for item in [x for x in self.todo if x[0] <= t]:
      self.todo.remove(item)
      _, n, v = item
      if n == "main":
        self.armed = not self.armed
        self.main_toggles += 1
        self.active &= self.armed
      elif n == "cancel":
        self.active = False
      elif n in ("set", "minus") and self.active:
        self.kph += MPH if n == "set" else -MPH
      elif n in ("set", "minus") and self.armed and self.set_allowed and not self.fault and not self.deaf:
        self.active, self.kph, self.ends_t = True, v, None
    if self.active:
      if (self.ends_t is not None and t - self.ends_t >= 40) or (self.last_info is not None and t - self.last_info > 110) or \
         (self.fault_t is not None and t - self.fault_t >= self.fault_ms):
        self.active = False
        self.why = (t, "ended" if self.ends_t is not None else "fault" if self.fault_t is not None else "silence")
    if self.drop_ms is not None and fault_at is not None and t >= fault_at + self.drop_ms:
      self.active, self.armed, self.drop_ms = False, self.armed and not self.main_drops, None


class Loop:
  def __init__(self, CP, CP_SP, pcm: Pcm, answers=True, start_ms=0, ack_reads=1):
    self.CI = CarInterface(CP, CP_SP)
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(CP_SP.safetyParam)
    self.safety.set_safety_hooks(CP.safetyConfigs[0].safetyModel.raw if hasattr(CP.safetyConfigs[0].safetyModel, "raw")
                                 else structs.CarParams.SafetyModel.mazda, CP.safetyConfigs[0].safetyParam)
    self.safety.init_tests()
    self.t = start_ms
    self.t0 = start_ms
    self.pcm, self.answers = pcm, answers
    self.radar_silent = False
    self.uds: list = []           # the radar's answers and the reads until they come
    self.ack_reads = ack_reads
    self.speeds = [pcm.kph] * 10  # CRZ_EVENTS shows the held speed 100 ms late
    self.fault_at = None
    self.echo: list = []          # openpilot's frames as the panda reports them back
    self.held = None              # openpilot's request in the race slot, and since when
    self.enabled = False
    self.accel = 0.
    self.long_state = LongCtrlState.pid
    self.wire: list = []          # (ms, who, addr, dat, bus): what reaches the car
    self.refused: list = []
    self.log: list = []
    self.late: list = []
    self.no_entry = False         # something of openpilot's own refuses to engage
    self.cancels = True           # openpilot cancels a cruise it does not drive

  @property
  def fallback(self):
    return self.CI.CC.radar_fallback

  def _packet(self, addr, bus, dat):
    return libsafety_py.make_CANPacket(addr, bus, dat)

  def _tx(self, addr, dat, bus):
    self.safety.set_timer((self.t * 1000) & 0xffffffff)
    pkt = self._packet(addr, bus, dat)
    if not self.safety.safety_tx_hook(pkt):
      self.refused.append((self.t, addr, bytes(dat), bus))
      self.echo.append((addr, dat, bus + 192))
      return
    # as the panda's can_send: the race slot keeps CRZ_INFO, the shadow slot CRZ_CTRL
    if bus == 0 and addr == 0x21b and self.safety.safety_race_slot() != libsafety_py.ffi.NULL:
      self.held = (pkt, self.t)
      return
    if bus == 0 and addr == 0x21c and self.safety.safety_shadow_slot() != libsafety_py.ffi.NULL:
      return
    self.wire.append((self.t, "op", addr, bytes(dat), bus))
    self.echo.append((addr, dat, bus + 128))
    if bus == 0:
      self.pcm.frame(self.t, addr, dat, self.v_kph)
      if addr == 0x764 and self.answers:
        if dat[:3] == b"\x02\x10\x02":
          self.radar_silent = True
          self.uds.append([self.ack_reads, bytes.fromhex("065002001901f400")])
        elif dat[:3] == b"\x02\x10\x01":
          self.radar_silent = False
          self.uds.append([self.ack_reads, bytes.fromhex("065001003201f400")])

  def _rx(self, addr, dat, bus):
    self.safety.set_timer((self.t * 1000) & 0xffffffff)
    pkt = self._packet(addr, bus, dat)
    self.safety.safety_rx_hook(pkt)
    if bus == 0 and addr in (0x21b, 0x21c, 0x9d):
      self.wire.append((self.t, "car", addr, bytes(dat), 0))
      if addr == 0x9d and self.pcm.pressed and not (dat[0] | (dat[1] & 0x80)):
        self.pcm.pressed = set()
      self.pcm.frame(self.t, addr, dat, self.v_kph)
    if bus == 0 and addr == 0x21b and self.held is not None and self.safety.safety_race_slot() != libsafety_py.ffi.NULL:
      out = libsafety_py.ffi.new('CANPacket_t *')
      if self.safety.safety_race_build(pkt, self.held[0], max(self.t - self.held[1], 0) * 1000, out):
        d = bytes(out[0].data[0:8])
        self.wire.append((self.t, "race", addr, d, 0))
        self.echo.append((addr, d, 128))
        self.pcm.frame(self.t, addr, d, self.v_kph)

  def step(self, frames, v_kph, driver_off=False, ms=10):
    """One CAN read. frames: [(addr, dat, bus)], the radar's among them, which stop with the radar silent."""
    self.v_kph = v_kph
    self.t += ms
    self.pcm.tick(self.t, self.fault_at)
    for u in self.uds:
      u[0] -= 1
    read = [(0x76c, d, 0) for n, d in self.uds if n <= 0]
    self.uds = [u for u in self.uds if u[0] > 0]
    self.speeds = [*self.speeds[1:], self.pcm.kph]
    for addr, dat, bus in frames:
      if bus == 0 and addr in RADAR_ADDRS and self.radar_silent:
        continue
      if bus == 0 and addr == 0x165:
        dat = bytes([(dat[0] & 0xf3) | (4 if self.pcm.armed and not self.pcm.active else 0) | (8 if self.pcm.active else 0)]) + dat[1:]
      elif bus == 0 and addr == 0x21f:
        raw = round((self.speeds[0] + 0.5) / 0.005)
        echo = max(0, min(255, round((self.pcm.accel + 4) * 31.75)))
        dat = raw.to_bytes(2, "big") + bytes([dat[2], echo]) + dat[4:]
      elif bus == 0 and addr == 0x21c and dat[0] & 0x10 and self.fault_at is None and self.enabled:
        self.fault_at = self.t
      read.append((addr, dat, bus))
    for addr, dat, bus in read:
      self._rx(addr, dat, bus)
    # the panda has the radar's answer a read before openpilot does: what openpilot sent meanwhile meets the panda gone over
    answers, self.late = self.late, [f for f in read if f[0] == 0x76c]
    read = answers + [f for f in read if f[0] != 0x76c]
    read += self.echo
    self.echo = []
    CS, _ = self.CI.update([(self.t * 1_000_000, read)])

    was = self.enabled
    ok = CS.canValid and not CS.accFaulted and not driver_off and not self.no_entry
    self.enabled = bool(ok and CS.cruiseState.enabled and (was or not getattr(self, "cruise_prev", False)))
    self.cruise_prev = CS.cruiseState.enabled
    CC = structs.CarControl()
    CC.enabled = was
    CC.longActive = was and not CS.gasPressed
    CC.cruiseControl.cancel = self.cancels and CS.cruiseState.enabled and not was
    CC.cruiseControl.override = was and CS.gasPressed
    CC.actuators.accel = self.accel if was else 0.
    CC.actuators.longControlState = self.long_state if was else LongCtrlState.off
    CC.hudControl.leadDistanceBars = 2
    CC_SP = structs.CarControlSP()
    CC_SP.zoompilot.planAccel = CC.actuators.accel
    _, sends = self.CI.apply(CC.as_reader(), CC_SP, self.t * 1_000_000)
    self.t += 5
    for addr, dat, bus in sends:
      self._tx(addr, bytes(dat), bus)
    self.t -= 5
    self.log.append(dict(t=self.t, op=was, cruise=CS.cruiseState.enabled, avail=CS.cruiseState.available,
                         valid=CS.canValid, fault=CS.accFaulted,
                         pcm=self.pcm.active, armed=self.pcm.armed, panda=bool(self.safety.get_controls_allowed()),
                         alert=self.CI.CC.radar_fallback_alert,
                         state=str(self.fallback.state) if self.fallback else "", kph=self.pcm.kph, set_kph=CS.cruiseState.speed * 3.6,
                         ecu=str(self.CI.CC.stock_ecu_state), aeb_off=self.CI.CC.stock_ecu_off, silent=self.radar_silent))
    return CS

  # what must hold for every run

  def check_one_master(self):
    """The radar and openpilot never both own CRZ_INFO: openpilot's own frames only with the radar off, but for frames of the
    radar's inside the 100 ms after its acknowledgement."""
    off = [t for t, who, addr, d, _ in self.wire if who == "op" and addr == 0x764 and d[:3] == b"\x02\x10\x02"]
    stand_in = [t for t, who, addr, _, _ in self.wire if who == "op" and addr in (0x21b, 0x21c)]
    radar = [t for t, who, addr, _, _ in self.wire if who == "car" and addr == 0x21b]
    if stand_in:
      assert off and min(stand_in) >= min(off)
    for t in stand_in:
      last = max((r for r in radar if r <= t), default=-1e9)
      asked = max((o for o in off if o <= t), default=None)
      assert asked is not None and last <= asked + 100, (t, last, asked)

  def gaps(self, a, b):
    """The longest wait between CRZ_INFO frames the PCM takes in [a, b] ms."""
    ts = sorted(t for t, _, addr, _, bus in self.wire if addr == 0x21b and bus == 0 and a <= t <= b)
    return max((y - x for x, y in zip(ts, ts[1:], strict=False)), default=None)
